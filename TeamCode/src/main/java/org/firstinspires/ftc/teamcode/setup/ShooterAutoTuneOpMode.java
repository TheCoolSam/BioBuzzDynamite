package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.match.AllianceColor;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.robot.FlywheelPair;
import org.firstinspires.ftc.teamcode.scoring.CompressionController;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer;
import org.firstinspires.ftc.teamcode.scoring.ShooterCalibrationStorage;
import org.firstinspires.ftc.teamcode.scoring.ShooterExperiment;
import org.firstinspires.ftc.teamcode.scoring.ShotDetector;
import org.firstinspires.ftc.teamcode.scoring.ShotSurface;
import org.firstinspires.ftc.teamcode.scoring.ShotTable;
import org.firstinspires.ftc.teamcode.scoring.TouchpadCall;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Setup 8: Shooter AutoTune (Phase 3 R14). Builds the shooting SURFACE (distance x rpm x hood x ball, with outcomes)
 * from labelled shots, suggests the next informative SAFE setting, and can propose better table values.
 *
 * <p>Needs Setup 3 (a shot table or bench values), Setup 5 (compression), Setup 6 (camera, for the distance) and
 * Setup 7 (ball path). Robot STILL for stationary trials (moving trials are recorded with their speed for later
 * validation; moving shots stay off until validated). Gamepad 1:
 * <ul>
 *   <li>DRIVE (slow, robot-centric): left stick drives, right stick X turns, hold LT for finer. Capped at 35 % power
 *       (15 % with LT). Driving is off while a ball is fired and until the shot is called; RT only fires once the
 *       sticks have been centred 0.5 s and the robot is still.</li>
 *   <li>Create+Triangle: STOP everything (drive, flywheel, ball path, turret); again to release. The Driver Station
 *       STOP button always works too.</li>
 *   <li>Create+Square / Create+Circle: alliance BLUE / RED (the turret tracks; distance from the camera).</li>
 *   <li>Y: ball type. LB: load one ball. RT: fire (waits for rpm, hood, compression).</li>
 *   <li>After the shot (lightbar BLUE): click the touchpad = MADE, or swipe one finger the way it missed: up = LONG,
 *       down = SHORT, left = LEFT, right = RIGHT. Lightbar GREEN = ready to fire, AMBER = not ready, RED = stopped.</li>
 *   <li>Button calls still work: A = MADE, D-pad up = LONG, down = SHORT, left = LEFT, right = RIGHT, X = other miss,
 *       B = INVALID (bad feed, hit something). Right stick up/down sets a MEASURED miss along the line (+ long)
 *       and R3 includes it - only measured values feed the model fit.</li>
 *   <li>Options: propose new table values from the surface (only if clearly more forgiving and well tested);
 *       Options again within 3 s saves them (the old table stays as last known good: Dynamite AutoTune).</li>
 * </ul>
 */
@TeleOp(name = "Setup 8: Shooter AutoTune", group = "Setup")
public final class ShooterAutoTuneOpMode extends HostedOpMode {
    private final org.firstinspires.ftc.teamcode.robot.LoopTimer loopTimer = new org.firstinspires.ftc.teamcode.robot.LoopTimer();
    private static final double FEED_SEC = 0.5, LOAD_TIMEOUT_SEC = 3.0, RPM_TOL = 0.03;
    private final boolean[] was = new boolean[20];

    @Override
    public void runOpMode() {
        org.firstinspires.ftc.teamcode.robot.BulkReads.auto(hardwareMap);   // one bulk read per hub, refreshed automatically
        MatchSettings settings = MatchSettings.load();
        MechanismProfiles mech = MechanismProfiles.load(settings);
        ShooterCalibrationStorage.Data bench = ShooterCalibrationStorage.load();
        List<String> missing = new ArrayList<String>();
        TurretSystem turret = new TurretSystem(hardwareMap, MatchSettings.turretSetup(), MatchSettings.hive(), missing);
        MatchOdometry odometry = new MatchOdometry(hardwareMap, settings, missing, false);
        Servo hood = null, compression = null;
        FlywheelPair flywheel = null;
        DcMotor intake = null, transfer = null, feeder = null;
        try {
            hood = hardwareMap.get(Servo.class, "hood");
            compression = hardwareMap.get(Servo.class, "compression");
            for (Servo s : new Servo[]{hood, compression}) if (s instanceof PwmControl) ((PwmControl) s).setPwmRange(new PwmControl.PwmRange(500, 2500, 20000));
            flywheel = FlywheelPair.map(hardwareMap, "flywheel", FlywheelPair.SECOND_NAME);
            flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(bench.p, bench.i, bench.d, bench.f));
        } catch (RuntimeException e) { missing.add("shooter: " + e.getMessage()); }
        intake = hardwareMap.tryGet(DcMotor.class, mech.intake.deviceName);
        transfer = hardwareMap.tryGet(DcMotor.class, mech.transfer.deviceName);
        feeder = hardwareMap.tryGet(DcMotor.class, mech.feeder.deviceName);
        boolean dedicated = mech.architecture == ScoringSequencer.Architecture.DEDICATED_FEEDER;
        if (intake == null) missing.add(mech.intake.deviceName);
        if (transfer == null) missing.add(mech.transfer.deviceName);
        if (dedicated && feeder == null) missing.add(mech.feeder.deviceName + " (DEDICATED_FEEDER selected in Setup 7)");
        BallColorSensor color = null;
        try { color = new BallColorSensor(BringUpStorage.colors()); color.initialize(hardwareMap); } catch (RuntimeException e) { color = null; }
        // Slow driving between shot spots (same motor names and directions as the match TeleOp).
        DcMotor[] drive = new DcMotor[4];
        String[] driveNames = {PedroConstants.FRONT_LEFT_MOTOR, PedroConstants.BACK_LEFT_MOTOR, PedroConstants.FRONT_RIGHT_MOTOR, PedroConstants.BACK_RIGHT_MOTOR};
        boolean[] driveReversed = DriveDirections.reversed();
        List<String> driveMissing = new ArrayList<String>();
        for (int i = 0; i < 4; i++) {
            drive[i] = hardwareMap.tryGet(DcMotor.class, driveNames[i]);
            if (drive[i] == null) { driveMissing.add(driveNames[i]); continue; }
            drive[i].setDirection(driveReversed[i] ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            drive[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            drive[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            drive[i].setPower(0);
        }
        boolean canDrive = driveMissing.isEmpty();
        TuningDrive driver = new TuningDrive(new TuningDrive.Config());
        boolean estop = false;
        CompressionController comp = new CompressionController(settings.compression(bench));
        ShotTable table = MatchSettings.shots();
        ShotSurface surface = ShotSurface.fromCsv(BringUpStorage.read(ShotSurface.FILE));
        ShooterExperiment design = new ShooterExperiment(new ShooterExperiment.Config());
        ShotDetector detector = ShotDetector.defaults();
        double tpr = bench.ticksPerRev > 0 ? bench.ticksPerRev : 28;

        AllianceColor alliance = AllianceColor.RED;
        while (!started() && !stopped()) {
            turret.initLoop(getRuntime());
            if (press(0, g1().y)) telemetry.addData("Turret", turret.confirmCentre(getRuntime()));
            telemetry.addLine("Setup 8: Shooter AutoTune. START, then drive slowly between spots (left stick, right stick X turns).");
            telemetry.addData("Driving", canDrive ? "slow drive ready (35 %, LT 15 %). Create+Triangle stops everything" : "OFF: missing " + driveMissing);
            telemetry.addData("Missing", missing.isEmpty() ? "nothing" : missing);
            telemetry.addData("Trials so far", "pollen %d, nectar %d", surface.count(BallType.POLLEN), surface.count(BallType.NECTAR));
            telemetry.update();
        }
        turret.start();
        if (!missing.isEmpty() && (flywheel == null || hood == null)) { telemetry.addLine("Cannot run: " + missing); telemetry.update(); while (active()) idle(); return; }

        BallType ball = BallType.POLLEN;
        ShooterExperiment.Next next = null;
        double loadUntil = -1, feedUntil = -1, ballSeenAt = -1, missAlong = 0, armedAt = -10;
        boolean waitingCall = false, missMeasured = false;
        double firedRange = Double.NaN, firedRpm = Double.NaN, firedHood = Double.NaN, firedSpeed = Double.NaN, firedComp = Double.NaN;
        double[] proposal = null;
        String msg = "LB load, RT fire. The next setting is chosen for you.";
        TouchpadCall calls = new TouchpadCall(PadSignals.savedConfig());
        PadSignals pad = new PadSignals();
        String lastCall = "";
        double prev = getRuntime();
        while (active()) {
            double now = getRuntime(), dt = Math.max(0.001, now - prev);
            prev = now;
            odometry.update(now);
            if (g1().back && g1().x) alliance = AllianceColor.BLUE;
            if (g1().back && g1().b) alliance = AllianceColor.RED;
            if (press(13, g1().back && g1().y)) {
                estop = !estop;
                if (estop) { turret.emergencyStop(); loadUntil = -1; feedUntil = -1; msg = "STOPPED: drive, flywheel, ball path, turret. Create+Triangle releases."; }
                else { turret.clearEmergencyStop(); msg = "Released."; }
            }
            TurretSystem.Request r = new TurretSystem.Request();
            r.nowSec = now; r.dt = dt; r.alliance = alliance; r.mode = TurretSystem.Mode.AUTO;
            r.robotX = odometry.x(); r.robotY = odometry.y(); r.headingDeg = odometry.poseHeadingDeg(); r.localized = odometry.usable();
            r.yawRateDegPerSec = odometry.yawRateDeg(); r.vForwardInPerSec = odometry.speedForward(); r.vLeftInPerSec = odometry.speedLeft();
            TurretSystem.Aim aim = turret.update(r);
            double range = aim.target.tagRangeIn;

            if (press(1, g1().y && !g1().back) && !waitingCall && !org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY) { ball = ball == BallType.POLLEN ? BallType.NECTAR : BallType.POLLEN; next = null; }
            if (next == null || !waitingCall && Double.isFinite(range) && press(2, g1().left_bumper)) {
                next = design.next(surface, table, ball, Double.isFinite(range) ? range : 72, ball == BallType.POLLEN ? bench.pollenRpm : bench.nectarRpm, bench.hoodPosition);
            }
            double wantRpm = next.rpm, wantHood = next.hood;
            comp.select(ball, CompressionController.Step.SHOOT, now);
            if (compression != null && Double.isFinite(comp.commanded())) compression.setPosition(comp.commanded());
            if (Double.isFinite(wantHood)) hood.setPosition(Math.max(0, Math.min(1, wantHood)));
            double actual = Math.abs(flywheel.getVelocity()) * 60 / tpr;
            boolean atSpeed = Double.isFinite(wantRpm) && Math.abs(actual - wantRpm) <= RPM_TOL * wantRpm;
            if (Double.isFinite(wantRpm) && !estop) flywheel.setVelocity(wantRpm * tpr / 60); else flywheel.setPower(0);

            // Load one ball (LB).
            if (g1().left_bumper && !waitingCall && !estop && loadUntil < now) { loadUntil = now + LOAD_TIMEOUT_SEC; ballSeenAt = -1; msg = "Loading..."; }
            boolean loading = now < loadUntil;
            if (loading && color != null && color.taught()) {
                try { color.read(); } catch (RuntimeException ignored) { }
                if (color.present()) { if (ballSeenAt < 0) ballSeenAt = now; if (!dedicated || now - ballSeenAt > 0.25) { loadUntil = -1; loading = false; msg = "Loaded. RT to fire."; } }
            }
            // Fire (RT) only when everything is ready and the distance is known.
            if (press(3, g1().right_trigger > 0.5) && !waitingCall) {
                if (estop) msg = "STOPPED: Create+Triangle releases";
                else if (!driver.still(now, Math.hypot(odometry.speedForward(), odometry.speedLeft()))) msg = "Stop driving first: sticks centred and the robot still, then RT";
                else if (!Double.isFinite(range)) msg = "No distance: the camera must see the HIVE tags";
                else if (!atSpeed) msg = String.format(Locale.US, "Flywheel %.0f / %.0f rpm: wait", actual, wantRpm);
                else if (!comp.ready(now)) msg = "Compression still moving";
                else {
                    feedUntil = now + FEED_SEC; waitingCall = true;
                    firedRange = range; firedRpm = wantRpm; firedHood = wantHood; firedComp = comp.commanded();
                    firedSpeed = Math.hypot(odometry.speedForward(), odometry.speedLeft());
                    missAlong = 0; missMeasured = false;
                    msg = "Fired. Call it: A made, Up long, Down short, Left/Right, X other, B invalid.";
                }
            }
            boolean feeding = now < feedUntil;
            detector.update(now, feeding, actual, wantRpm);
            if (detector.exit() && !dedicated) feedUntil = -1;   // ball out: stop the transfer before the next one goes
            double push = !estop && (loading || (!dedicated && feeding)) ? 0.6 : 0;
            if (estop) { loading = false; feeding = false; }
            if (intake != null) intake.setPower(mech.intake.output(loading && !estop ? 0.6 : 0, dt));
            if (transfer != null) transfer.setPower(mech.transfer.output(push, dt));
            if (feeder != null) feeder.setPower(mech.feeder.output(dedicated && feeding ? 1 : 0, dt));

            // Drive: off while stopped, while a ball is fired and until the shot is called (clean trials).
            double[] dp = driver.powers(g1().left_stick_x, g1().left_stick_y, g1().right_stick_x,
                    g1().left_trigger > 0.3, canDrive && !estop && !feeding && !waitingCall, now);
            for (int i = 0; i < 4; i++) if (drive[i] != null) drive[i].setPower(dp[i]);

            // The call.
            TouchpadCall.Call touch = PadSignals.read(calls, g1(), now);
            if (waitingCall && !feeding) {
                missAlong = Math.max(-48, Math.min(48, missAlong - g1().right_stick_y * 12 * dt));
                if (press(4, g1().right_stick_button)) missMeasured = !missMeasured;
                ShotSurface.Outcome o = press(5, g1().a) ? ShotSurface.Outcome.MADE : press(6, g1().dpad_up) ? ShotSurface.Outcome.LONG
                        : press(7, g1().dpad_down) ? ShotSurface.Outcome.SHORT : press(8, g1().dpad_left) ? ShotSurface.Outcome.LEFT
                        : press(9, g1().dpad_right) ? ShotSurface.Outcome.RIGHT : press(10, g1().x && !g1().back) ? ShotSurface.Outcome.MISS
                        : press(11, g1().b && !g1().back) ? ShotSurface.Outcome.INVALID : null;
                if (o == null && touch != null) {
                    o = outcome(touch);
                    lastCall = "touchpad: " + touch;
                }
                if (o != null) {
                    double miss = o == ShotSurface.Outcome.MADE ? 0 : missMeasured ? missAlong : Double.NaN;
                    surface.add(new ShotSurface.Trial(ball, firedRange, firedRpm, firedHood, firedComp, firedSpeed, o, miss, Double.NaN));
                    boolean ok = BringUpStorage.write(ShotSurface.FILE, surface.toCsv());
                    waitingCall = false;
                    next = design.next(surface, table, ball, firedRange, ball == BallType.POLLEN ? bench.pollenRpm : bench.nectarRpm, bench.hoodPosition);
                    msg = o + " recorded" + (ok ? "" : " (SAVE FAILED: " + BringUpStorage.lastError() + ")") + ". " + next.describe();
                    pad.show(g1(), PadSignals.State.RECORDED, now);
                }
            }
            // Lightbar: red stopped, blue waiting for your call, green ready to fire, amber not ready.
            boolean readyToFire = Double.isFinite(range) && atSpeed && comp.ready(now) && !loading;
            pad.show(g1(), estop ? PadSignals.State.STOPPED : waitingCall ? PadSignals.State.WAITING_CALL
                    : readyToFire ? PadSignals.State.READY : PadSignals.State.NOT_READY, now);

            // Proposal (Options twice).
            if (press(12, g1().options) && Double.isFinite(range)) {
                if (proposal != null && now - armedAt <= 3) {
                    table.put(ball, range, proposal[0], proposal[1]);
                    msg = MatchSettings.saveShots(table) ? String.format(Locale.US, "TABLE UPDATED at %.0f in: %.0f rpm, hood %.3f (old kept as last known good)", range, proposal[0], proposal[1])
                            : "SAVE FAILED: " + BringUpStorage.lastError();
                    proposal = null;
                } else {
                    proposal = ShooterExperiment.promote(surface, table, ball, range, 0.1, 4);
                    armedAt = now;
                    msg = proposal == null ? "No proposal: the surface is not clearly more forgiving here yet (or too few trials)"
                            : String.format(Locale.US, "PROPOSE %.0f rpm, hood %.3f (forgiving %.2f vs %.2f now). Options again to save.", proposal[0], proposal[1], proposal[2], proposal[3]);
                }
            }

            ShotSurface.Fit fit = surface.fit(ball);
            telemetry.addLine(msg);
            telemetry.addData("Ball / distance", "%s  %s", ball, Double.isFinite(range) ? String.format(Locale.US, "%.0f in", range) : "NO TARGET");
            telemetry.addData("Setting", "%s", next.describe());
            telemetry.addData("Flywheel", "%.0f / %.0f rpm%s", actual, wantRpm, atSpeed ? " READY" : "");
            telemetry.addData("Here", "forgiving %s, support %.1f", fmt(surface.reliability(ball, Double.isFinite(range) ? range : 72, wantRpm, wantHood)),
                    surface.support(ball, Double.isFinite(range) ? range : 72, wantRpm, wantHood));
            telemetry.addData("Model", fit.describe());
            telemetry.addData("Trials", "pollen %d, nectar %d", surface.count(BallType.POLLEN), surface.count(BallType.NECTAR));
            if (waitingCall) telemetry.addData("Measured miss", "%s%.0f in (right stick, R3 toggles)", missMeasured ? "" : "(not used) ", missAlong);
            if (waitingCall) telemetry.addLine("CALL IT: click the touchpad = MADE, swipe = where it missed (up long, down short, left, right)");
            if (!calls.lastIgnored().isEmpty()) telemetry.addData("Touchpad", calls.lastIgnored());
            else if (!lastCall.isEmpty()) telemetry.addData("Last call", lastCall);
            telemetry.addData("Turret", aim.status);
            telemetry.addData("Drive", !canDrive ? "OFF: missing " + driveMissing : estop ? "STOPPED (Create+Triangle releases)"
                    : feeding || waitingCall ? "paused until the shot is called" : g1().left_trigger > 0.3 ? "slow (fine)" : "slow");
            telemetry.addData("Loop", loopTimer.tickAndDescribe(getRuntime()));
            telemetry.update();
        }
        for (DcMotor m : drive) if (m != null) m.setPower(0);
        flywheel.setPower(0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
        if (feeder != null) feeder.setPower(0);
        turret.stop();
    }

    /** Touchpad call to an outcome (the swipe size is shown, not used: only measured misses feed the model fit). */
    static ShotSurface.Outcome outcome(TouchpadCall.Call c) {
        switch (c.kind) {
            case MADE: return ShotSurface.Outcome.MADE;
            case LONG: return ShotSurface.Outcome.LONG;
            case SHORT: return ShotSurface.Outcome.SHORT;
            case LEFT: return ShotSurface.Outcome.LEFT;
            default: return ShotSurface.Outcome.RIGHT;
        }
    }

    private static String fmt(double v) { return Double.isFinite(v) ? String.format(Locale.US, "%.2f", v) : "-"; }

    private boolean press(int i, boolean b) { boolean p = b && !was[i]; was[i] = b; return p; }
}
