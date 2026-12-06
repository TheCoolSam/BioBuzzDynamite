package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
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
import org.firstinspires.ftc.teamcode.scoring.MovingLead;
import org.firstinspires.ftc.teamcode.scoring.ShooterCalibrationStorage;
import org.firstinspires.ftc.teamcode.scoring.ShotTable;
import org.firstinspires.ftc.teamcode.scoring.ShotTrim;
import org.firstinspires.ftc.teamcode.scoring.ShotTrimStorage;
import org.firstinspires.ftc.teamcode.setup.BallColorSensor;
import org.firstinspires.ftc.teamcode.setup.BringUpStorage;
import org.firstinspires.ftc.teamcode.setup.DriveDirections;
import org.firstinspires.ftc.teamcode.setup.MatchOdometry;
import org.firstinspires.ftc.teamcode.setup.MatchSettings;
import org.firstinspires.ftc.teamcode.setup.MatchTurret;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The match TeleOp. Needs no Pedro tuning, turret encoder or feeder; a missing device is listed and the rest
 * keeps working. Run "BIOBUZZ Tuning" first: tracking, hood and compression stay off until it is done.
 *
 * <p><b>Turret on its centre mark before INIT, robot still.</b> INIT: Square = blue, Circle = red.
 *
 * <p>PS5 controllers. Driver 1: left stick drives (robot-centric), right stick turns. R2 intake + transfer, L2 both
 * backwards, R1 SHOOT (feeds once the flywheel is at speed), HOLD SQUARE = transfer + intake forward no matter what
 * (pushes the ball into the flywheel even if it is not at speed), L1 slow, Cross keeps the intake on, Circle flywheel
 * off, D-pad down straight-line hold, D-pad right switches ball, D-pad up turret tracking on/off. Pit only: Create +
 * Square forgets driver 2's corrections, Create + D-pad up/down changes the lead for moving shots.
 * <br>Driver 2: TRIANGLE switches AUTO / MANUAL. AUTO: the turret follows the tags; call each shot: Cross made, Circle
 * missed, D-pad up long, D-pad down short, D-pad left/right landed left/right. MANUAL: left stick turns the turret,
 * right stick moves the hood up/down, R1 shoots (same rules as driver 1's R1).
 * <br>The turret tracks without an alliance (any HIVE); picking one (INIT: Square blue, Circle red) only filters tags.
 */
@TeleOp(name = "BIOBUZZ Match", group = "Competition")
public final class BioBuzzMatchTeleOp extends OpMode {
    private static final double READY_FRACTION = 0.04, COMPRESSION_SETTLE_SEC = 0.3;
    private static final double POLLEN_SQUEEZE_SEC = 0.7, POLLEN_OPEN_SEC = 0.4;   // R1 pollen cycle
    private double fireStartedAt;
    private boolean wasShooting;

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
    private boolean flywheelOn, latch, holdOn = true, tracking = false, wasLoaded, wasReady, manual;   // turret stays straight; driver 2 Triangle = manual, driver 1 D-pad up = auto aim
    private double hoodTrim, lastHeldAt = -9;
    private boolean squeeze;
    private double range = 60, lastShotRange = 60, lastSec, lastTurnSec, settledAt, lastRumble, lastCall = -1;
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
    }

    @Override public void init_loop() {
        MatchSetup.pickFromGamepad(gamepad1.x, gamepad1.b);
        telemetry.addLine("TURRET ON ITS CENTRE MARK?  Nothing moves until START.");
        telemetry.addData("ALLIANCE: press Square = BLUE, Circle = RED", MatchSetup.alliance());
        telemetry.addData("Missing", missing.isEmpty() ? "nothing" : missing.toString());
        telemetry.addData("Not tuned yet", notTuned());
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
        double[] p = BasicDrive.powers(clip(x), clip(y), clip(yaw), 1);
        for (int i = 0; i < 4; i++) set(drive[i], p == null ? 0 : p[i] * scale);
        telemetry.addData("Drive", "robot-centric | straight-line hold %s", holdOn ? "on" : "OFF");
    }

    // ---------------------------------------------------------------- turret
    private static final double MANUAL_MAX_DEG_PER_SEC = 100, MANUAL_ACCEL = 500;
    private static boolean manualFlip;   // stays until the app restarts
    private double manualRate;

    private void turretLoop(double dt) {
        AllianceColor a = MatchSetup.alliance();
        if (edge(5, gamepad1.dpad_up && !gamepad1.back)) tracking = !tracking;
        if (edge(21, gamepad2.y)) { manual = !manual; gamepad2.rumbleBlips(manual ? 2 : 1); }
        turret.look(a);   // UNKNOWN: any HIVE's tags
        if (Double.isFinite(turret.rangeIn)) range = turret.rangeIn;
        lead = MovingLead.of(odometry.speedForward(), odometry.speedLeft(), turret.angleDeg(), settings.leadScale);
        if (manual) {
            // Options flips the stick if the turret goes the wrong way. Cross (hold) brings it back to the middle.
            if (edge(22, gamepad2.options)) { manualFlip = !manualFlip; gamepad2.rumbleBlips(manualFlip ? 2 : 1); }
            if (gamepad2.a) { manualRate = 0; turret.center(dt); }
            else {
                // Smooth stick: small dead zone, gentle near the middle (fine aim), full speed at the edge,
                // and the speed ramps instead of jumping so the servo keeps up and does not overshoot.
                double x = gamepad2.left_stick_x, mag = Math.max(0, (Math.abs(x) - 0.08) / 0.92);
                double want = Math.signum(x) * (0.3 * mag + 0.7 * mag * mag * mag) * MANUAL_MAX_DEG_PER_SEC;
                if (gamepad2.dpad_right) want = 15;   // D-pad left/right: slow, steady nudge
                if (gamepad2.dpad_left) want = -15;
                if (manualFlip) want = -want;
                double maxStep = MANUAL_ACCEL * dt;
                manualRate += Math.max(-maxStep, Math.min(maxStep, want - manualRate));
                if (want == 0 && Math.abs(manualRate) < 20) manualRate = 0;   // stop right away when let go
                turret.move(manualRate, false, 0, 0, dt);
            }
            hoodTrim = Math.max(-0.4, Math.min(0.4, hoodTrim - stick(gamepad2.right_stick_y) * 0.25 * dt));
        } else if (tracking) turret.move(0, true, odometry.yawRateDeg(), lead.leftDeg + Math.toDegrees(trim.aimRad()), dt, odometry.headingDeg());
        else turret.center(dt);
        if (manual) telemetry.addData("Driver 2 turret", "L stick turn%s | D-pad L/R slow | hold Cross = middle | Options = flip stick", manualFlip ? " (FLIPPED)" : "");
        telemetry.addData("Turret", "%s %s%s", manual ? "MANUAL (driver 2)" : "AUTO", turret.describe(),
                manual || tracking ? (!settings.turretDone ? " | NOT CALIBRATED" : "") : " | LOCKED STRAIGHT");
    }

    // ---------------------------------------------------------------- shooter, intake, transfer
    private void shooterLoop(double now) {
        if (edge(7, gamepad1.dpad_right)) setBall(ball == BallType.POLLEN ? BallType.NECTAR : BallType.POLLEN, now);
        if (edge(10, gamepad1.a && !gamepad1.options)) { latch = !latch; gamepad1.rumbleBlips(latch ? 2 : 1); }

        // The colour sensor sees the next ball: it picks the compression and speed, and spins the flywheel up.
        boolean taught = color != null && color.taught(), loaded = false;
        if (taught) {
            try {
                color.read();
                loaded = color.present();
                BallType seen = color.classify();
                // Three readings in a row, so one odd reading between two touching balls does not move the compression.
                otherBallVotes = loaded && seen != null && seen != ball ? otherBallVotes + 1 : 0;
                if (otherBallVotes >= 3) { setBall(seen, now); otherBallVotes = 0; }
            } catch (RuntimeException e) { taught = false; loaded = false; }   // unplugged: same as not taught
            wasLoaded = loaded;
        }
        if (gamepad1.b) { flywheelOn = false; latch = false; }

        // Pollen only gets in with the compression open (nectar setting). Squeeze it once it is in (at the sensor),
        // keep squeezing while R1 pushes it into the wheel, then open again for the next ball.
        // Without a taught sensor: squeeze pollen while R1 is held.
        boolean shooting = gamepad1.right_bumper || (manual && gamepad2.right_bumper);
        if (loaded || shooting) lastHeldAt = now;
        boolean squeezeNow = ball == BallType.POLLEN && (taught ? now - lastHeldAt < 0.6 : shooting);
        // Holding R1 on pollen: squeeze (shoot this ball), then open (let the next one in), and repeat, so a
        // full path of pollen does not stay squeezed shut after the first shot.
        if (shooting && !wasShooting) fireStartedAt = now;
        wasShooting = shooting;
        if (shooting && ball == BallType.POLLEN) squeezeNow = (now - fireStartedAt) % (POLLEN_SQUEEZE_SEC + POLLEN_OPEN_SEC) < POLLEN_SQUEEZE_SEC;
        if (squeezeNow && !squeeze) settledAt = now + COMPRESSION_SETTLE_SEC;   // let it close before feeding
        squeeze = squeezeNow;

        double shotRange = range * lead.rangeScale, target = shooterServos(shotRange) * trim.rpmScale(range), rpm = 0;
        if (flywheel != null) {
            double tpr = bench.ticksPerRev > 0 ? bench.ticksPerRev : 28;
            rpm = Math.abs(flywheel.getVelocity()) * 60 / tpr;
            if (flywheelOn) flywheel.setVelocity(target * tpr / 60); else flywheel.setPower(0);
        }
        boolean ready = flywheelOn && Math.abs(rpm - target) <= READY_FRACTION * target && now >= settledAt;
        boolean fire = gamepad1.right_bumper || (manual && gamepad2.right_bumper), push = gamepad1.x && !gamepad1.back;
        if (fire && !flywheelOn && !gamepad1.b) flywheelOn = true;
        boolean feeding = fire && ready || push;
        if (feeding && !push) lastShotRange = range;
        // Ready to shoot: once each time it gets up to speed.
        if (ready && !wasReady && now - lastRumble > 0.6) { gamepad1.rumble(1, 1, 250); telemetry.speak("ready"); lastRumble = now; }
        wasReady = ready;

        // No feeder: the transfer pushes balls into the flywheel, so only R1 may run it with a ball at the wheel.
        // While collecting it stops once a ball reaches the colour sensor. Without the sensor it stops while the wheel spins.
        boolean canLift = taught ? !loaded : !flywheelOn && rpm < 300;
        boolean eject = gamepad1.left_trigger > 0.3, collecting = gamepad1.right_trigger > 0.3 || latch;
        set(intake, eject ? -1 : collecting || feeding ? 1 : 0);
        set(transfer, eject ? -1 : feeding || (collecting && canLift && !fire) ? 1 : 0);

        telemetry.addData("Ball", "%s (compression %s)%s", ball, squeeze ? "SQUEEZED for pollen" : "open (nectar)",
                !taught ? "  SENSOR NOT TAUGHT: run Setup 2, or D-pad right switches" : loaded ? "  LOADED" : "");
        if (taught && color.last() != null) telemetry.addData("Colour sensor", "%s  %.0f mm",
                color.classify() == null ? (loaded ? "ball, colour unknown" : "no ball") : color.classify(), color.last().distanceMm);
        telemetry.addData("Flywheel", "%s  %.0f / %.0f rpm%s", flywheelOn ? "on" : "OFF", rpm, target, ready ? "  READY" : "");
        telemetry.addData("Distance", "%.0f in%s", range, Double.isFinite(turret.rangeIn) ? "" : "  (no tag: last one seen)");
    }

    private void setBall(BallType type, double now) {
        ball = type;
        settledAt = now + COMPRESSION_SETTLE_SEC;   // let the compression servo arrive before feeding
    }

    /** Sets hood and compression for this ball and distance; returns the flywheel speed. */
    private double shooterServos(double shotRange) {
        double[] shot = shots.at(ball, shotRange);
        if (settings.servosDone) {
            if (hood != null) hood.setPosition(Math.max(0, Math.min(1, (shot == null ? bench.hoodPosition : shot[1]) + (manual ? hoodTrim : 0))));
            if (compression != null) compression.setPosition(squeeze ? bench.pollenCompression : bench.nectarCompression);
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
