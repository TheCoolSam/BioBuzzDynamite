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
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.auto.HeadingHold;
import org.firstinspires.ftc.teamcode.match.AllianceColor;
import org.firstinspires.ftc.teamcode.match.MatchSetup;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.robot.BasicDrive;
import org.firstinspires.ftc.teamcode.robot.FlywheelPair;
import org.firstinspires.ftc.teamcode.robot.JamMonitor;
import org.firstinspires.ftc.teamcode.scoring.CompressionController;
import org.firstinspires.ftc.teamcode.scoring.MovingShot;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer;
import org.firstinspires.ftc.teamcode.scoring.ServoSettleEstimate;
import org.firstinspires.ftc.teamcode.scoring.ShooterCalibrationStorage;
import org.firstinspires.ftc.teamcode.scoring.ShotLog;
import org.firstinspires.ftc.teamcode.scoring.ShotTable;
import org.firstinspires.ftc.teamcode.scoring.ShotTrim;
import org.firstinspires.ftc.teamcode.scoring.ShotTrimStorage;
import org.firstinspires.ftc.teamcode.setup.BallColorSensor;
import org.firstinspires.ftc.teamcode.setup.BringUpStorage;
import org.firstinspires.ftc.teamcode.setup.DriveDirections;
import org.firstinspires.ftc.teamcode.setup.MatchOdometry;
import org.firstinspires.ftc.teamcode.setup.MatchSettings;
import org.firstinspires.ftc.teamcode.setup.MechanismProfiles;
import org.firstinspires.ftc.teamcode.setup.TurretSystem;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The match TeleOp (the registered competition OpMode). ONE driver can play the whole match; driver 2 is optional.
 * A missing device is listed and the rest keeps working.
 *
 * <p>Owners: {@link ScoringSequencer} owns intake, transfer, feeder and the flywheel on/off; {@link TurretSystem} owns
 * the turret, the Limelight and HIVE targeting; the driver owns the chassis (chassis assist only adds a turn while the
 * driver holds shoot and is NOT turning).
 *
 * <p><b>Driver 1 (PS5)</b>: left stick drive (robot-centric), right stick turn, L1 slow. R2 intake (hold), Cross keeps
 * the intake on, L2 everything backwards. <b>Hold R1 = SHOOT</b>: the flywheel spins, the turret aims, and each ball is
 * fed only when everything is ready; while R1 is held and the right stick is centred, the chassis may turn to keep
 * the HIVE in the turret's reach. <b>Hold Square = MANUAL SHOT</b> (vision down): fires when the flywheel is at speed,
 * without needing a target. Triangle: keep the flywheel spinning on/off. Circle: flywheel off. D-pad up: turret auto
 * aim on/off (on by default). D-pad down: straight-line hold. D-pad right: ball type (only without the colour sensor).
 * INIT: Square BLUE, Circle RED, Triangle = "turret is on its centre mark" (CR turret). Create + D-pad left: confirm the
 * centre again mid-match. Pit: Create + Square forgets driver 2's corrections, Create + D-pad up/down lead.
 *
 * <p><b>Driver 2 (optional)</b>: Triangle turret MANUAL on/off (Limelight trouble): left stick turns it, D-pad L/R
 * nudges, hold Cross centres, right stick trims the hood, R1 = manual shot. Share: turret emergency stop (again to
 * release). Otherwise calls each shot for the log and the trims: Cross made, Circle missed, D-pad up long, down short,
 * left/right.
 */
@TeleOp(name = "BIOBUZZ Match", group = "Competition")
public final class BioBuzzMatchTeleOp extends OpMode {
    private static final double MANUAL_MAX_DEG_PER_SEC = 120;
    /** Chassis assist: deg/s requested -> turn power. Conservative until the robot's turn rate is measured. */
    private static final double ASSIST_POWER_PER_DEG_PER_SEC = 1.0 / 360, ASSIST_MAX_POWER = 0.3;

    private final DcMotor[] drive = new DcMotor[4];
    private DcMotor intake, transfer, feeder;
    private FlywheelPair flywheel;
    private Servo hood, compression;
    private VoltageSensor battery;
    private BallColorSensor color;
    private TurretSystem turret;
    private MatchOdometry odometry;
    private final List<String> missing = new ArrayList<String>();

    private MatchSettings settings;
    private MechanismProfiles mech;
    private ShooterCalibrationStorage.Data bench;
    private ShotTable shots;
    private ShotTrim trim;
    private CompressionController comp;
    private ServoSettleEstimate hoodSettle;
    private final ScoringSequencer seq = new ScoringSequencer(new ScoringSequencer.Config());
    private JamMonitor transferJam, feederJam;
    private final ShotLog log = new ShotLog();
    private final MovingShot.Config moving = new MovingShot.Config();

    private BallType ball = BallType.POLLEN;
    private boolean keepSpinning, spinSuppressed, latch, holdOn = true, tracking = true, manual, turretStop;
    private double hoodTrim, lastSec, lastTurnSec, lastRumble, lastCall = -1, holdHood = Double.NaN, holdRpm = Double.NaN, feedStart = Double.NaN;
    private double range = 60, lastShotRange = 60, loopAvg, loopMax;
    private int holdFaults;
    private HeadingHold hold;
    private ScoringSequencer.Output out = new ScoringSequencer.Output();
    private TurretSystem.Aim aim = new TurretSystem.Aim();
    private String note = "", centreNote = "";
    private final boolean[] was = new boolean[40];
    private static boolean manualFlip;   // stays until the app restarts

    @Override public void init() {
        settings = MatchSettings.load();
        mech = MechanismProfiles.load(settings);
        bench = ShooterCalibrationStorage.load();
        shots = MatchSettings.shots();
        trim = ShotTrimStorage.load();
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

        String[] names = {PedroConstants.FRONT_LEFT_MOTOR, PedroConstants.BACK_LEFT_MOTOR, PedroConstants.FRONT_RIGHT_MOTOR, PedroConstants.BACK_RIGHT_MOTOR};
        boolean[] reversed = DriveDirections.reversed();
        for (int i = 0; i < 4; i++) drive[i] = motor(names[i], reversed[i], true);
        intake = motor(mech.intake.deviceName, false, true);
        transfer = motor(mech.transfer.deviceName, false, true);
        feeder = motor(mech.feeder.deviceName, false, false);   // optional: the DC feeder is still being built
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
        try { battery = hardwareMap.voltageSensor.iterator().next(); } catch (RuntimeException e) { battery = null; }
        try { color = new BallColorSensor(BringUpStorage.colors()); color.initialize(hardwareMap); }
        catch (RuntimeException e) { color = null; missing.add(BallColorSensor.NAME); }
        turret = new TurretSystem(hardwareMap, MatchSettings.turretSetup(), MatchSettings.hive(), missing);
        odometry = new MatchOdometry(hardwareMap, settings, missing, true);
        comp = new CompressionController(settings.compression(bench));
        hoodSettle = new ServoSettleEstimate(settings.hoodFullMoveSec, 0.05);
        transferJam = new JamMonitor(jamConfig(mech.transfer.stallAmps));
        feederJam = new JamMonitor(jamConfig(mech.feeder.stallAmps));
        moving.ballSpeedInPerSec = settings.ballSpeedInPerSec;
        moving.releaseDelaySec = settings.releaseDelaySec;
        moving.muzzleForwardIn = settings.muzzleForwardIn;
        moving.scale = settings.leadScale;
        moving.maxValidatedSpeedInPerSec = settings.maxMovingShotInPerSec;
    }

    private static JamMonitor.Config jamConfig(double amps) { JamMonitor.Config c = new JamMonitor.Config(); c.stallAmps = amps; return c; }

    @Override public void init_loop() {
        double now = getRuntime();
        MatchSetup.pickFromGamepad(gamepad1.x, gamepad1.b);
        turret.initLoop(now);
        if (edge(30, gamepad1.y)) centreNote = turret.confirmCentre(now);
        telemetry.addLine("Nothing moves until START.");
        telemetry.addData("ALLIANCE: Square = BLUE, Circle = RED", MatchSetup.alliance());
        if (turret.needsCentreConfirm()) telemetry.addLine(">>> TURRET ON ITS CENTRE MARK, then press TRIANGLE <<<");
        if (!centreNote.isEmpty()) telemetry.addData("Turret centre", centreNote);
        telemetry.addData("Turret", turret.setup().describe());
        telemetry.addData("Missing", missing.isEmpty() ? "nothing" : missing.toString());
        telemetry.addData("Not set up yet", notTuned());
        telemetry.addData("Feeder", feeder == null ? "NOT FITTED: the transfer feeds (as at the Dec 5 event)" : mech.feeder.describe());
        telemetry.addData("Compression", comp.calibrated() ? comp.describe(now) : "NOT CALIBRATED: automatic shots blocked, Square = manual shot");
    }

    private String notTuned() {
        StringBuilder s = new StringBuilder();
        if (!settings.servosDone) s.append("hood+compression (limp)  ");
        if (!turret.setup().usable()) s.append("turret: ").append(turret.setup().problems().get(0)).append("  ");
        if (!turret.targeting().calibration().problems().isEmpty()) s.append("vision: ").append(turret.targeting().calibration().problems().get(0)).append("  ");
        if (!settings.odometryDone) s.append("Pinpoint pods (no moving shots, no chassis assist memory)  ");
        if (shots.size(BallType.POLLEN) == 0) s.append("pollen shot map  ");
        if (color == null || !color.taught()) s.append("ball colours (Setup 2)");
        return s.length() == 0 ? "nothing" : s.toString();
    }

    @Override public void start() {
        turret.start();
        if (settings.servosDone) for (Servo s : new Servo[]{hood, compression}) if (s instanceof PwmControl) ((PwmControl) s).setPwmEnable();
        lastSec = getRuntime();
    }

    @Override public void loop() {
        double now = getRuntime(), dt = Math.max(0.001, now - lastSec);
        lastSec = now;
        loopAvg += 0.05 * (dt - loopAvg);
        loopMax = Math.max(loopMax * 0.995, dt);
        odometry.update(now);
        turretLoop(now, dt);
        driveLoop(now);
        shooterLoop(now, dt);
        helperLoop(now);
        telemetry.addData("Alliance", MatchSetup.alliance() == AllianceColor.UNKNOWN ? "NOT PICKED: aiming at any HIVE" : MatchSetup.alliance());
        telemetry.addData("Loop", "%.0f ms avg, %.0f ms max", loopAvg * 1000, loopMax * 1000);
        if (!missing.isEmpty()) telemetry.addData("MISSING", missing);
        if (!note.isEmpty()) telemetry.addLine(note);
    }

    @Override public void stop() {
        for (DcMotor m : drive) set(m, 0);
        set(intake, 0); set(transfer, 0); set(feeder, 0);
        if (flywheel != null) flywheel.setPower(0);
        if (turret != null) turret.stop();
        if (log.size() > 0) BringUpStorage.write("biobuzz_shotlog_" + System.currentTimeMillis() / 1000 + ".csv", log.toCsv());
    }

    // ---------------------------------------------------------------- driving
    private void driveLoop(double now) {
        double x = stick(gamepad1.left_stick_x), y = stick(-gamepad1.left_stick_y), yaw = stick(-gamepad1.right_stick_x);
        double heading = odometry.headingDeg();
        if (edge(4, gamepad1.dpad_down && !gamepad1.back)) { holdOn = !holdOn; hold = null; holdFaults = 0; }
        if (yaw != 0) { lastTurnSec = now; hold = null; }
        else if (holdOn && now - lastTurnSec > 0.3 && Double.isFinite(heading)) {
            if (hold == null) { hold = new HeadingHold(new HeadingHold.Config()); hold.setTarget(heading); }
            if (x != 0 || y != 0) yaw = hold.correction(heading);
            else hold.setTarget(heading);
            if (hold.faulted()) {
                hold = null;
                if (++holdFaults >= 4) { holdOn = false; note = "Straight-line hold turned itself off (D-pad down: on)"; }
            }
        }
        double scale = gamepad1.left_bumper ? 0.45 : 1.0;
        // Chassis assist: only while shoot is held and the right stick is centred (the driver always wins).
        double assist = Math.max(-ASSIST_MAX_POWER, Math.min(ASSIST_MAX_POWER, aim.chassisDegPerSec * ASSIST_POWER_PER_DEG_PER_SEC));
        if (assist != 0) { yaw = assist / scale; hold = null; }
        double[] p = BasicDrive.powers(clip(x), clip(y), clip(yaw), 1);
        for (int i = 0; i < 4; i++) set(drive[i], p == null ? 0 : p[i] * scale);
        telemetry.addData("Drive", "robot-centric | straight hold %s%s", holdOn ? "on" : "OFF", assist != 0 ? String.format(Locale.US, " | CHASSIS ASSIST %.0f deg/s", aim.chassisDegPerSec) : "");
    }

    // ---------------------------------------------------------------- turret
    private void turretLoop(double now, double dt) {
        if (edge(23, gamepad2.back)) {
            turretStop = !turretStop;
            gamepad2.rumbleBlips(turretStop ? 3 : 1);
            if (turretStop) turret.emergencyStop(); else turret.clearEmergencyStop();
        }
        if (edge(31, gamepad1.back && gamepad1.dpad_left)) centreNote = turret.confirmCentre(now);
        if (edge(5, gamepad1.dpad_up && !gamepad1.back)) tracking = !tracking;
        if (edge(21, gamepad2.y)) { manual = !manual; gamepad2.rumbleBlips(manual ? 2 : 1); }
        double manualLeft = 0;
        if (manual) {
            if (edge(22, gamepad2.options)) { manualFlip = !manualFlip; gamepad2.rumbleBlips(manualFlip ? 2 : 1); }
            double sx = gamepad2.left_stick_x, mag = Math.max(0, (Math.abs(sx) - 0.08) / 0.92);
            double want = Math.signum(sx) * (0.3 * mag + 0.7 * mag * mag * mag) * MANUAL_MAX_DEG_PER_SEC;
            if (gamepad2.dpad_right) want = 15;
            if (gamepad2.dpad_left) want = -15;
            if (manualFlip) want = -want;
            manualLeft = -want;   // stick right = turret right; + = left in the turret code
            hoodTrim = Math.max(-0.4, Math.min(0.4, hoodTrim - stick(gamepad2.right_stick_y) * 0.25 * dt));
        }
        boolean shootHeld = gamepad1.right_bumper;
        TurretSystem.Request r = new TurretSystem.Request();
        r.nowSec = now; r.dt = dt; r.alliance = MatchSetup.alliance();
        r.mode = manual ? (gamepad2.a ? TurretSystem.Mode.HOLD_CENTER : TurretSystem.Mode.MANUAL) : tracking ? TurretSystem.Mode.AUTO : TurretSystem.Mode.HOLD_CENTER;
        r.manualDegPerSec = manualLeft;
        r.leadLeftDeg = Math.toDegrees(trim.aimRad()) + movingLead().aimLeftDeg;
        r.robotX = odometry.x(); r.robotY = odometry.y(); r.headingDeg = odometry.headingDeg(); r.localized = odometry.usable();
        r.driverTurning = stick(gamepad1.right_stick_x) != 0;
        r.assistAllowed = shootHeld && !manual;
        r.aimToleranceIn = settings.aimToleranceIn;
        aim = turret.update(r);
        if (Double.isFinite(aim.target.tagRangeIn)) range = aim.target.tagRangeIn;
        telemetry.addData("Turret", "%s%s", manual ? "MANUAL (driver 2) " : tracking ? "AUTO " : "HOLD ", aim.status);
        telemetry.addData("Target", aim.target.describe());
        if (!centreNote.isEmpty() && turret.needsCentreConfirm()) telemetry.addData("Turret centre", "NOT CONFIRMED: Create + D-pad left with the turret on its mark");
    }

    private MovingShot.Result movingLead() {
        if (!settings.odometryDone) return new MovingShot.Result();
        return MovingShot.solve(moving, odometry.speedForward(), odometry.speedLeft(), odometry.yawRateDeg(), aim.turretDeg, aim.turretVelDegPerSec,
                aim.target.horizontalIn, turret.targeting().calibration().camera.pivotForwardIn, turret.targeting().calibration().camera.pivotLeftIn);
    }

    // ---------------------------------------------------------------- shooter, intake, transfer, feeder
    private void shooterLoop(double now, double dt) {
        if (edge(7, gamepad1.dpad_right)) ball = ball == BallType.POLLEN ? BallType.NECTAR : BallType.POLLEN;
        if (edge(10, gamepad1.a && !gamepad1.options)) { latch = !latch; gamepad1.rumbleBlips(latch ? 2 : 1); }
        if (edge(11, gamepad1.y)) { keepSpinning = !keepSpinning; spinSuppressed = false; }
        if (gamepad1.b) { keepSpinning = false; spinSuppressed = true; latch = false; }

        boolean taught = color != null && color.taught(), atStage = false;
        BallType seen = null;
        if (taught) {
            try { color.read(); atStage = color.present(); seen = color.classify(); }
            catch (RuntimeException e) { taught = false; }
        }
        boolean autoShoot = gamepad1.right_bumper && !manual;
        boolean manualShot = (gamepad1.x && !gamepad1.back) || (manual && gamepad2.right_bumper);
        if (autoShoot || manualShot) spinSuppressed = false;
        MovingShot.Result mv = movingLead();
        boolean staged = taught && atStage || seq.latchedBall() != null;
        boolean flywheelWanted = !spinSuppressed && (keepSpinning || autoShoot || manualShot || (mech.autoSpinWhenStaged && staged));

        // Shot settings for the latched ball and distance; frozen while a ball goes in.
        BallType b = out.ball != null ? out.ball : ball;
        double shotRange = Double.isFinite(mv.distanceIn) && Double.isFinite(aim.target.horizontalIn) && aim.target.horizontalIn > 1 ? range * mv.distanceIn / aim.target.horizontalIn : range;
        double[] entry = shots.at(b, shotRange);
        double targetRpm = (entry != null ? entry[0] : b == BallType.POLLEN ? bench.pollenRpm : bench.nectarRpm) * trim.rpmScale(range);
        double hoodPos = Math.max(0, Math.min(1, (entry == null ? bench.hoodPosition : entry[1]) + (manual ? hoodTrim : 0)));
        if (out.freezeShotSettings && Double.isFinite(holdRpm)) { targetRpm = holdRpm; hoodPos = holdHood; } else { holdRpm = targetRpm; holdHood = hoodPos; }
        if (settings.servosDone && hood != null) hood.setPosition(hoodSettle.command(hoodPos, now));
        comp.select(b, out.compressionShoot ? CompressionController.Step.SHOOT : CompressionController.Step.LOAD, now);
        if (settings.servosDone && compression != null && Double.isFinite(comp.commanded())) compression.setPosition(comp.commanded());

        double tpr = bench.ticksPerRev > 0 ? bench.ticksPerRev : 28;
        double rpm = flywheel == null ? Double.NaN : Math.abs(flywheel.getVelocity()) * 60 / tpr;
        ScoringSequencer.Input in = new ScoringSequencer.Input();
        in.nowSec = now;
        in.flywheelEnabled = flywheelWanted;
        in.autoShoot = autoShoot;
        in.manualShoot = manualShot && !autoShoot;
        in.collect = gamepad1.right_trigger > 0.3 || latch;
        in.eject = gamepad1.left_trigger > 0.3;
        in.rpm = rpm; in.targetRpm = targetRpm;
        in.batteryVolts = battery == null ? Double.NaN : battery.getVoltage();
        in.stageSensor = taught; in.ballAtStage = atStage; in.sensedType = seen; in.fallbackType = ball;
        in.compCalibrated = comp.calibrated(); in.compReady = comp.ready(now);
        in.hoodReady = !settings.servosDone || hood == null || hoodSettle.ready(now);
        in.aimOk = aim.aimOk && mv.allowed;
        in.aimWhy = !aim.aimOk ? aim.aimWhy : mv.why;
        in.feederFitted = feeder != null;
        in.jamFault = transferJam.state() == JamMonitor.State.FAULT || feederJam.state() == JamMonitor.State.FAULT;
        in.estop = false;
        out = seq.update(in);

        if (flywheel != null) { if (out.flywheelOn) flywheel.setVelocity(targetRpm * tpr / 60); else flywheel.setPower(0); }
        boolean feeding = out.state == ScoringSequencer.State.FEED_ONE_BALL;
        if (feeding && Double.isNaN(feedStart)) feedStart = now;
        double tAmps = current(transfer, mech.transfer.stallAmps), fAmps = current(feeder, mech.feeder.stallAmps);
        double tw = out.transfer, fw = out.feeder;
        if (!in.eject) {
            tw = transferJam.update(tw, tAmps, atStage, feeder == null && feeding, now);
            fw = feederJam.update(fw, fAmps, atStage, feeding, now);
        }
        set(intake, mech.intake.output(out.intake, 0.02));
        set(transfer, mech.transfer.output(tw, 0.02));
        set(feeder, mech.feeder.output(fw, 0.02));
        if (out.shotReleased) logShot(now, rpm, targetRpm, hoodPos, mv);
        if (out.ready && now - lastRumble > 0.6) { gamepad1.rumble(1, 1, 200); lastRumble = now; }

        telemetry.addData("Shooter", out.status);
        telemetry.addData("Flywheel", "%.0f / %.0f rpm%s", Double.isFinite(rpm) ? rpm : 0, targetRpm, out.flywheelOn ? "" : " (off)");
        telemetry.addData("Ball", "%s%s", b, !taught ? "  NO COLOUR SENSOR: D-pad right picks the type" : atStage ? "  STAGED" : "");
        telemetry.addData("Compression", comp.describe(now));
        telemetry.addData("Hood", "%.3f %s", hoodPos, hoodSettle.ready(now) ? "(settled, ESTIMATED)" : "(moving, ESTIMATED)");
        telemetry.addData("Jams", "transfer %s | feeder %s", transferJam.describe(), feeder == null ? "not fitted" : feederJam.describe());
        telemetry.addData("Moving shot", mv.describe());
    }

    private double current(DcMotor m, double stallAmps) {
        if (!Double.isFinite(stallAmps) || !(m instanceof DcMotorEx)) return Double.NaN;   // not read unless used (loop time)
        try { return ((DcMotorEx) m).getCurrent(CurrentUnit.AMPS); } catch (RuntimeException e) { return Double.NaN; }
    }

    private void logShot(double now, double rpm, double targetRpm, double hoodPos, MovingShot.Result mv) {
        ShotLog.Shot s = new ShotLog.Shot();
        s.timeSec = now; s.ball = String.valueOf(seq.latchedBall() != null ? seq.latchedBall() : out.ball); s.manual = out.manual || out.status.contains("MANUAL");
        s.targetCell = String.valueOf(aim.target.upCell); s.hiveState = String.valueOf(aim.target.state);
        s.robotX = odometry.x(); s.robotY = odometry.y(); s.headingDeg = odometry.headingDeg(); s.speedFwd = odometry.speedForward(); s.speedLeft = odometry.speedLeft();
        s.turretDeg = aim.turretDeg; s.turretVel = aim.turretVelDegPerSec; s.aimErrDeg = aim.errorDeg; s.targetSource = String.valueOf(aim.target.source);
        s.targetAgeMs = aim.target.ageSec * 1000; s.distanceIn = aim.target.horizontalIn; s.rpmTarget = targetRpm; s.rpmBefore = holdRpm; s.rpmMin = rpm;
        s.hood = hoodPos; s.compression = comp.commanded(); s.feeder = feeder == null ? "transfer" : "feeder";
        s.releaseDelaySec = Double.isFinite(feedStart) ? now - feedStart : Double.NaN; s.evidence = out.releaseEvidence;
        log.add(s);
        feedStart = Double.NaN;
        lastShotRange = range;
    }

    // ---------------------------------------------------------------- driver 2 calls the shots
    private void helperLoop(double now) {
        boolean free = now - lastCall > 0.4, called = false;
        if (edge(12, gamepad2.a && !gamepad2.options && !manual) && free) { trim.made(); log.outcome("made"); called = true; }
        if (edge(13, gamepad2.b && !gamepad2.options && !manual) && free) { trim.missed(); log.outcome("missed"); called = true; }
        if (edge(14, gamepad2.dpad_up && !manual) && free) { trim.shotLong(lastShotRange); log.outcome("long"); called = true; }
        if (edge(15, gamepad2.dpad_down && !manual) && free) { trim.shotShort(lastShotRange); log.outcome("short"); called = true; }
        if (edge(16, gamepad2.dpad_left && !manual) && free) { trim.shotLeft(); log.outcome("left"); called = true; }
        if (edge(17, gamepad2.dpad_right && !manual) && free) { trim.shotRight(); log.outcome("right"); called = true; }
        if (called) lastCall = now;
        boolean pit = gamepad1.back;
        if (edge(18, pit && gamepad1.x)) trim.reset();
        if (edge(19, pit && gamepad1.dpad_up)) setLead(0.1);
        if (edge(20, pit && gamepad1.dpad_down)) setLead(-0.1);
        if (trim.takeDirty()) { ShotTrimStorage.save(trim); gamepad2.rumbleBlips(2); } else if (called) gamepad2.rumbleBlips(1);
        telemetry.addData("Corrections", "%s | shots logged %d", trim.describe(), log.size());
        if (manual) telemetry.addData("Manual hood", "%+.2f (driver 2 right stick)", hoodTrim);
    }

    private void setLead(double change) {
        settings.leadScale = Math.max(0, Math.min(3, settings.leadScale + change));
        moving.scale = settings.leadScale;
        settings.save();
        note = String.format(Locale.US, "Moving-shot lead %.1f (saved)", settings.leadScale);
    }

    // ---------------------------------------------------------------- helpers
    private DcMotor motor(String name, boolean reversed, boolean required) {
        try {
            DcMotor m = hardwareMap.get(DcMotor.class, name);
            m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setPower(0);
            return m;
        } catch (RuntimeException e) { if (required) missing.add(name); return null; }
    }

    private Servo servo(String name) {
        try {
            Servo s = hardwareMap.get(Servo.class, name);
            if (s instanceof PwmControl) { ((PwmControl) s).setPwmRange(TurretSystem.AXON); ((PwmControl) s).setPwmDisable(); }
            return s;
        } catch (RuntimeException e) { missing.add(name); return null; }
    }

    private boolean edge(int i, boolean now) { boolean p = now && !was[i]; was[i] = now; return p; }
    private static void set(DcMotor m, double p) { if (m != null) m.setPower(p); }
    private static double stick(double v) { return Math.abs(v) < 0.05 ? 0 : v; }
    private static double clip(double v) { return Math.max(-1, Math.min(1, v)); }
}
