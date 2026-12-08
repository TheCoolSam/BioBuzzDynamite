package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.auto.HeadingHold;
import org.firstinspires.ftc.teamcode.match.AllianceColor;
import org.firstinspires.ftc.teamcode.match.MatchSetup;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.robot.BasicDrive;
import org.firstinspires.ftc.teamcode.robot.FlywheelPair;
import org.firstinspires.ftc.teamcode.robot.JamMonitor;
import org.firstinspires.ftc.teamcode.scoring.CompressionController;
import org.firstinspires.ftc.teamcode.scoring.MovingLead;
import org.firstinspires.ftc.teamcode.scoring.ShooterCalibrationStorage;
import org.firstinspires.ftc.teamcode.scoring.ShooterStateMachine;
import org.firstinspires.ftc.teamcode.scoring.ShotTable;
import org.firstinspires.ftc.teamcode.scoring.ShotTrim;
import org.firstinspires.ftc.teamcode.scoring.ShotTrimStorage;
import org.firstinspires.ftc.teamcode.setup.BallColorSensor;
import org.firstinspires.ftc.teamcode.setup.BringUpStorage;
import org.firstinspires.ftc.teamcode.setup.DriveDirections;
import org.firstinspires.ftc.teamcode.setup.MatchOdometry;
import org.firstinspires.ftc.teamcode.setup.MatchSettings;
import org.firstinspires.ftc.teamcode.setup.MatchTurret;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The match TeleOp (the registered competition OpMode). A missing device is listed and the rest keeps working.
 *
 * <p>Shared logic: {@link ShooterStateMachine} decides when a ball may be fed, {@link CompressionController} sets the
 * pollen/nectar gap and says when it has (estimated) arrived, {@link JamMonitor} un-jams the transfer a bounded number
 * of times, and {@link MatchTurret} picks the target ({@code HiveTargetSelector}) and, with a calibrated feedback
 * wire, aims with the measured angle. Without the feedback wire the turret is held straight.
 *
 * <p>PS5 controllers. Driver 1: left stick drives (robot-centric), right stick turns, L1 slow, D-pad down straight-line
 * hold. R2 intake + transfer (stops at the ball sensor), Cross keeps the intake on, L2 both backwards. R1 starts the
 * flywheel and, held, SHOOTS (feeds only when the shooter is READY). Circle flywheel off. HOLD SQUARE = OVERRIDE:
 * transfer + intake forward no matter what. D-pad right switches ball type. D-pad up: turret auto aim on/off
 * (measured turret only). Pit only: Create + Square forgets driver 2's corrections, Create + D-pad up/down lead.
 * <br>Driver 2: TRIANGLE switches turret AUTO / MANUAL (measured turret only). MANUAL: left stick turns, D-pad L/R
 * nudges, hold Cross centres, right stick trims the hood, R1 shoots. SHARE: turret emergency stop (press again to
 * release). AUTO: call each shot: Cross made, Circle missed, D-pad up long, down short, left/right.
 */
@TeleOp(name = "BIOBUZZ Match", group = "Competition")
public final class BioBuzzMatchTeleOp extends OpMode {
    /** After a pollen shot the plate opens this long so the next pollen can get in (Dec 5 value, not tuned). */
    private static final double POLLEN_OPEN_SEC = 0.4;
    /** Chassis assist: deg/s requested -> turn power. Conservative until the robot's turn rate is measured. */
    private static final double ASSIST_POWER_PER_DEG_PER_SEC = 1.0 / 360, ASSIST_MAX_POWER = 0.3;
    private final ShooterStateMachine shooter = new ShooterStateMachine(new ShooterStateMachine.Config());
    private CompressionController comp;
    private JamMonitor jam;
    private double openUntil, assistYaw;
    private boolean turretStop;
    private ShooterStateMachine.Output shot = new ShooterStateMachine.Output();

    private final DcMotor[] drive = new DcMotor[4];
    private DcMotor intake, transfer;
    private FlywheelPair flywheel;
    private Servo hood, compression;
    private BallColorSensor color;
    private MatchTurret turret;
    private MatchOdometry odometry;
    private final List<String> missing = new ArrayList<String>();

    private MatchSettings settings;
    private ShooterCalibrationStorage.Data bench;
    private ShotTable shots;
    private ShotTrim trim;

    private BallType ball = BallType.POLLEN;
    private boolean flywheelOn, latch, holdOn = true, tracking = false, manual;   // turret stays straight; driver 2 Triangle = manual, driver 1 D-pad up = auto aim
    private double hoodTrim, lastHeldAt = -9;
    private double range = 60, lastShotRange = 60, lastSec, lastTurnSec, lastRumble, lastCall = -1;
    private int holdFaults, otherBallVotes;
    private HeadingHold hold;
    private MovingLead lead = MovingLead.of(0, 0, 0, 0);
    private String note = "";
    private final boolean[] was = new boolean[32];

    @Override public void init() {
        settings = MatchSettings.load();
        bench = ShooterCalibrationStorage.load();
        shots = MatchSettings.shots();
        trim = ShotTrimStorage.load();
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

        String[] names = {PedroConstants.FRONT_LEFT_MOTOR, PedroConstants.BACK_LEFT_MOTOR,
                PedroConstants.FRONT_RIGHT_MOTOR, PedroConstants.BACK_RIGHT_MOTOR};
        boolean[] reversed = DriveDirections.reversed();
        for (int i = 0; i < 4; i++) drive[i] = motor(names[i], reversed[i]);
        intake = motor("intake", DriveDirections.intakeReversed());
        transfer = motor("transfer", DriveDirections.transferReversed());
        try {
            flywheel = FlywheelPair.map(hardwareMap, "flywheel", FlywheelPair.SECOND_NAME);
            flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(bench.p, bench.i, bench.d, bench.f));
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            flywheel.setPower(0);
        } catch (RuntimeException e) { flywheel = null; missing.add("flywheel"); }
        hood = servo("hood");
        compression = servo("compression");
        try { color = new BallColorSensor(BringUpStorage.colors()); color.initialize(hardwareMap); }
        catch (RuntimeException e) { color = null; missing.add(BallColorSensor.NAME); }
        turret = new MatchTurret(hardwareMap, settings, missing);
        odometry = new MatchOdometry(hardwareMap, settings, missing, true);
        comp = new CompressionController(settings.compression(bench));
        JamMonitor.Config jc = new JamMonitor.Config();
        jc.stallAmps = settings.transferStallAmps;
        jam = new JamMonitor(jc);
    }

    @Override public void init_loop() {
        MatchSetup.pickFromGamepad(gamepad1.x, gamepad1.b);
        telemetry.addLine("TURRET ON ITS CENTRE MARK?  Nothing moves until START.");
        telemetry.addData("ALLIANCE: press Square = BLUE, Circle = RED", MatchSetup.alliance());
        telemetry.addData("Missing", missing.isEmpty() ? "nothing" : missing.toString());
        telemetry.addData("Not tuned yet", notTuned());
        telemetry.addData("Turret", turret.feedbackReady() || turret.feedbackStatus().startsWith("OK") ? "measured" : (turret.continuous() ? "STOPPED (CR, no trusted angle): " : "held STRAIGHT: ") + turret.feedbackStatus());
        telemetry.addData("Compression", comp.calibrated() ? "ok" : "NOT CALIBRATED");
    }

    private String notTuned() {
        String s = (settings.servosDone ? "" : "hood+compression (they stay limp)  ") + (settings.turretDone ? "" : "turret (no tracking)  ")
                + (settings.odometryDone ? "" : "Pinpoint pods (no moving shots)  ") + (shots.size(BallType.POLLEN) > 0 ? "" : "pollen shots  ")
                + (color != null && color.taught() ? "" : "ball colours (Setup 2)");
        return s.isEmpty() ? "nothing" : s;
    }

    @Override public void start() {
        turret.start();
        shooterServos(range);
        // Position first, then power, so nothing runs to the end of its travel.
        if (settings.servosDone) for (Servo s : new Servo[]{hood, compression}) if (s instanceof PwmControl) ((PwmControl) s).setPwmEnable();
        lastSec = getRuntime();
    }

    @Override public void loop() {
        double now = getRuntime(), dt = Math.max(0.001, now - lastSec);
        lastSec = now;
        odometry.update(now);
        driveLoop(now);
        turretLoop(dt);
        shooterLoop(now);
        helperLoop(now);
        telemetry.addData("Alliance", MatchSetup.alliance() == AllianceColor.UNKNOWN ? "not picked: aiming at any HIVE" : MatchSetup.alliance());
        if (!missing.isEmpty()) telemetry.addData("MISSING", missing);
        if (!note.isEmpty()) telemetry.addLine(note);
    }

    @Override public void stop() {
        for (DcMotor m : drive) set(m, 0);
        set(intake, 0);
        set(transfer, 0);
        if (flywheel != null) flywheel.setPower(0);
        if (turret != null) turret.stop();
    }

    // ---------------------------------------------------------------- driving
    private void driveLoop(double now) {
        double x = stick(gamepad1.left_stick_x), y = stick(-gamepad1.left_stick_y), yaw = stick(-gamepad1.right_stick_x);
        double heading = odometry.headingDeg();
        if (edge(4, gamepad1.dpad_down && !gamepad1.back)) { holdOn = !holdOn; hold = null; holdFaults = 0; }

        // Keeps the robot pointing the same way while it drives, so it goes straight.
        if (yaw != 0) { lastTurnSec = now; hold = null; }
        else if (holdOn && now - lastTurnSec > 0.3 && Double.isFinite(heading)) {
            if (hold == null) { hold = new HeadingHold(new HeadingHold.Config()); hold.setTarget(heading); }
            if (x != 0 || y != 0) yaw = hold.correction(heading);
            else hold.setTarget(heading);
            if (hold.faulted()) {   // hit by a robot: carry on from the new heading. Again and again: something is wrong.
                hold = null;
                if (++holdFaults >= 4) { holdOn = false; note = "Straight-line hold turned itself off (D-pad down: on)"; }
            }
        }
        double scale = gamepad1.left_bumper ? 0.45 : 1.0;
        // Turret near its limit: the chassis helps turn (only while the driver is not turning; see TurretAimSolver).
        if (stick(gamepad1.right_stick_x) == 0) yaw += assistYaw / scale;
        double[] p = BasicDrive.powers(clip(x), clip(y), clip(yaw), 1);
        for (int i = 0; i < 4; i++) set(drive[i], p == null ? 0 : p[i] * scale);
        telemetry.addData("Drive", "robot-centric | straight-line hold %s", holdOn ? "on" : "OFF");
    }

    // ---------------------------------------------------------------- turret
    private static final double MANUAL_MAX_DEG_PER_SEC = 100;
    private static boolean manualFlip;   // stays until the app restarts

    private void turretLoop(double dt) {
        AllianceColor a = MatchSetup.alliance();
        double now = getRuntime();
        turret.readFeedback(now);
        turret.look(a);   // UNKNOWN: any HIVE's tags
        if (Double.isFinite(turret.rangeIn)) range = turret.rangeIn;
        lead = MovingLead.of(odometry.speedForward(), odometry.speedLeft(), turret.angleDeg(), settings.leadScale);
        assistYaw = 0;
        boolean measured = turret.feedbackReady();
        if (edge(23, gamepad2.back)) {
            turretStop = !turretStop;
            gamepad2.rumbleBlips(turretStop ? 3 : 1);
            if (turretStop) turret.emergencyStop(); else turret.clearStop();
        }
        if (measured && !turretStop) {
            if (edge(5, gamepad1.dpad_up && !gamepad1.back)) tracking = !tracking;
            if (edge(21, gamepad2.y)) { manual = !manual; gamepad2.rumbleBlips(manual ? 2 : 1); }
            double manualLeft = 0;
            if (manual) {
                if (edge(22, gamepad2.options)) { manualFlip = !manualFlip; gamepad2.rumbleBlips(manualFlip ? 2 : 1); }
                double x = gamepad2.left_stick_x, mag = Math.max(0, (Math.abs(x) - 0.08) / 0.92);
                double want = Math.signum(x) * (0.3 * mag + 0.7 * mag * mag * mag) * MANUAL_MAX_DEG_PER_SEC;
                if (gamepad2.dpad_right) want = 15;
                if (gamepad2.dpad_left) want = -15;
                if (manualFlip) want = -want;
                manualLeft = -want;   // stick right = turret right; the turret code uses + = left
                hoodTrim = Math.max(-0.4, Math.min(0.4, hoodTrim - stick(gamepad2.right_stick_y) * 0.25 * dt));
            }
            MatchTurret.AimMode mode = manual ? (gamepad2.a ? MatchTurret.AimMode.HOLD_CENTER : MatchTurret.AimMode.MANUAL)
                    : tracking ? MatchTurret.AimMode.AUTO : MatchTurret.AimMode.HOLD_CENTER;
            boolean driverTurning = stick(gamepad1.right_stick_x) != 0;
            String st = turret.aimMeasured(mode, manualLeft, lead.leftDeg + Math.toDegrees(trim.aimRad()),
                    odometry.x(), odometry.y(), odometry.headingDeg(), odometry.usable(), driverTurning, dt);
            assistYaw = Math.max(-ASSIST_MAX_POWER, Math.min(ASSIST_MAX_POWER, turret.chassisAssistDegPerSec() * ASSIST_POWER_PER_DEG_PER_SEC));
            telemetry.addData("Turret", "%s %s", manual ? "MANUAL (driver 2)" : tracking ? "AUTO" : "HOLD CENTRE", st);
        } else {
            // No trusted angle: hold straight (Dec 5 decision, and never move a turret we cannot measure).
            if (!turretStop) turret.center(dt); else turret.hold();
            telemetry.addData("Turret", turretStop ? "EMERGENCY STOP (driver 2 Share releases)" : (turret.continuous() ? "STOPPED | " : "HELD STRAIGHT | ") + turret.feedbackStatus());
        }
        telemetry.addData("Target", turret.target().describe());
    }

    // ---------------------------------------------------------------- shooter, intake, transfer
    private void shooterLoop(double now) {
        if (edge(7, gamepad1.dpad_right)) ball = ball == BallType.POLLEN ? BallType.NECTAR : BallType.POLLEN;
        if (edge(10, gamepad1.a && !gamepad1.options)) { latch = !latch; gamepad1.rumbleBlips(latch ? 2 : 1); }

        // The ball sensor sees the next ball and picks pollen / nectar (three readings in a row).
        boolean taught = color != null && color.taught(), loaded = false;
        if (taught) {
            try {
                color.read();
                loaded = color.present();
                BallType seen = color.classify();
                otherBallVotes = loaded && seen != null && seen != ball ? otherBallVotes + 1 : 0;
                if (otherBallVotes >= 3) { ball = seen; otherBallVotes = 0; }
            } catch (RuntimeException e) { taught = false; loaded = false; }   // unplugged: same as not taught
        }

        // Flywheel: R1 starts it, Circle stops it. Nothing else turns it on.
        boolean fire = gamepad1.right_bumper || (manual && gamepad2.right_bumper);
        if (gamepad1.b) { flywheelOn = false; latch = false; }
        else if (fire) flywheelOn = true;

        // Compression: pollen enters OPEN (nectar gap) and is shot SQUEEZED. After each pollen shot it opens for
        // POLLEN_OPEN_SEC so the next pollen can get in.
        boolean squeeze = ball == BallType.POLLEN && (loaded || fire) && now >= openUntil;
        comp.select(ball, squeeze ? CompressionController.Step.SHOOT : CompressionController.Step.LOAD, now);
        boolean compReady = !comp.calibrated() || comp.ready(now);

        double shotRange = range * lead.rangeScale, target = shooterServos(shotRange) * trim.rpmScale(range), rpm = Double.NaN;
        if (flywheel != null) rpm = Math.abs(flywheel.getVelocity()) * 60 / (bench.ticksPerRev > 0 ? bench.ticksPerRev : 28);
        shot = shooter.update(flywheelOn, fire, rpm, target, compReady, !taught || loaded, now);
        if (flywheel != null) {
            double tpr = bench.ticksPerRev > 0 ? bench.ticksPerRev : 28;
            if (shot.flywheelOn) flywheel.setVelocity(target * tpr / 60); else flywheel.setPower(0);
        }
        if (shot.shotSeen) { lastShotRange = range; if (ball == BallType.POLLEN) openUntil = now + POLLEN_OPEN_SEC; }
        if (shot.justBecameReady && now - lastRumble > 0.6) { gamepad1.rumble(1, 1, 250); telemetry.speak("ready"); lastRumble = now; }

        // Intake and transfer. Order of authority: L2 eject, Square override, shooter state machine, collecting.
        boolean eject = gamepad1.left_trigger > 0.3, push = gamepad1.x && !gamepad1.back;
        boolean collecting = gamepad1.right_trigger > 0.3 || latch;
        boolean feeding = shot.state == ShooterStateMachine.State.FEEDING;
        // Pollen re-load: while R1 is held and the plate is open after a shot, push the next pollen in.
        boolean reload = fire && ball == BallType.POLLEN && now < openUntil;
        // Lift while collecting until a ball reaches the sensor; without a sensor, only while the shooter is off.
        boolean canLift = taught ? !loaded : shot.state == ShooterStateMachine.State.OFF;
        double transferWant;
        if (eject) transferWant = -1;
        else if (push) transferWant = 1;
        else if (shot.transfer != 0) transferWant = shot.transfer;
        else if (reload) transferWant = 1;
        else transferWant = collecting && canLift && !fire ? 1 : 0;
        double amps = Double.NaN;
        if (transfer instanceof DcMotorEx) try { amps = ((DcMotorEx) transfer).getCurrent(CurrentUnit.AMPS); } catch (RuntimeException ignored) { }
        double transferPower = eject || push ? transferWant : jam.update(transferWant, amps, loaded, feeding, now);
        set(intake, (eject ? -1 : collecting || feeding || push ? 1 : 0) * settings.intakePower);
        set(transfer, transferPower * settings.transferPower);

        telemetry.addData("Shooter", "%s%s", shooter.describe(), push ? " | OVERRIDE (Square)" : "");
        telemetry.addData("Ball", "%s%s", ball, !taught ? "  SENSOR NOT TAUGHT: run Setup 2, or D-pad right switches" : loaded ? "  LOADED" : "");
        telemetry.addData("Compression", comp.describe(now));
        if (taught && color.last() != null) telemetry.addData("Colour sensor", "%s  %.0f mm",
                color.classify() == null ? (loaded ? "ball, colour unknown" : "no ball") : color.classify(), color.last().distanceMm);
        telemetry.addData("Flywheel", "%.0f / %.0f rpm", Double.isFinite(rpm) ? rpm : 0, target);
        telemetry.addData("Transfer", "jam: %s%s", jam.describe(), Double.isFinite(amps) ? String.format(Locale.US, " | %.1f A", amps) : "");
        telemetry.addData("Distance", "%.0f in%s", range, Double.isFinite(turret.rangeIn) ? "" : "  (no tag: last one seen)");
    }

    /** Sets the hood for this ball and distance (compression is set by the CompressionController); returns the rpm. */
    private double shooterServos(double shotRange) {
        double[] shot = shots.at(ball, shotRange);
        if (settings.servosDone) {
            if (hood != null) hood.setPosition(Math.max(0, Math.min(1, (shot == null ? bench.hoodPosition : shot[1]) + (manual ? hoodTrim : 0))));
            if (compression != null && Double.isFinite(comp.commanded())) compression.setPosition(comp.commanded());
        }
        return shot != null ? shot[0] : ball == BallType.POLLEN ? bench.pollenRpm : bench.nectarRpm;
    }

    // ---------------------------------------------------------------- driver 2 calls the shots
    private void helperLoop(double now) {
        // A double tap within 0.4 s is one call.
        boolean free = now - lastCall > 0.4, called = false;
        if (edge(11, gamepad2.a && !gamepad2.options && !manual) && free) { trim.made(); called = true; }
        if (edge(12, gamepad2.b && !gamepad2.options && !manual) && free) { trim.missed(); called = true; }
        if (edge(13, gamepad2.dpad_up && !manual) && free) { trim.shotLong(lastShotRange); called = true; }
        if (edge(14, gamepad2.dpad_down && !manual) && free) { trim.shotShort(lastShotRange); called = true; }
        if (edge(15, gamepad2.dpad_left && !manual) && free) { trim.shotLeft(); called = true; }
        if (edge(16, gamepad2.dpad_right && !manual) && free) { trim.shotRight(); called = true; }
        if (called) lastCall = now;
        boolean pit = gamepad1.back;
        if (edge(17, pit && gamepad1.x)) trim.reset();
        if (edge(19, pit && gamepad1.dpad_up)) setLead(0.1);
        if (edge(20, pit && gamepad1.dpad_down)) setLead(-0.1);
        // One blip: call counted. Two: the aim was corrected.
        if (trim.takeDirty()) { ShotTrimStorage.save(trim); gamepad2.rumbleBlips(2); } else if (called) gamepad2.rumbleBlips(1);
        telemetry.addData("Corrections", trim.describe());
        if (manual) telemetry.addData("Manual hood", "%+.2f (driver 2 right stick)", hoodTrim);
    }

    private void setLead(double change) {
        settings.leadScale = Math.max(0, Math.min(3, settings.leadScale + change));
        settings.save();
        note = String.format(Locale.US, "Moving-shot lead %.1f (saved)", settings.leadScale);
    }

    // ---------------------------------------------------------------- helpers
    private DcMotor motor(String name, boolean reversed) {
        try {
            DcMotor m = hardwareMap.get(DcMotor.class, name);
            m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setPower(0);
            return m;
        } catch (RuntimeException e) { missing.add(name); return null; }
    }

    private Servo servo(String name) {
        try {
            Servo s = hardwareMap.get(Servo.class, name);
            if (s instanceof PwmControl) { ((PwmControl) s).setPwmRange(MatchTurret.AXON); ((PwmControl) s).setPwmDisable(); }
            return s;
        } catch (RuntimeException e) { missing.add(name); return null; }
    }

    private boolean edge(int i, boolean now) { boolean p = now && !was[i]; was[i] = now; return p; }
    private static void set(DcMotor m, double p) { if (m != null) m.setPower(p); }
    private static double stick(double v) { return Math.abs(v) < 0.05 ? 0 : v; }
    private static double clip(double v) { return Math.max(-1, Math.min(1, v)); }
}
