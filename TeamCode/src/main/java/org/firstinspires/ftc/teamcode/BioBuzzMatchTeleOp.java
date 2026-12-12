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
import org.firstinspires.ftc.teamcode.scoring.BallCountCorrection;
import org.firstinspires.ftc.teamcode.robot.DriverControls;
import org.firstinspires.ftc.teamcode.robot.DriverFeedback;
import org.firstinspires.ftc.teamcode.robot.FaultDomains;
import org.firstinspires.ftc.teamcode.scoring.BallInventory;
import org.firstinspires.ftc.teamcode.scoring.BallRetention;
import org.firstinspires.ftc.teamcode.scoring.IntakeCountCheck;
import org.firstinspires.ftc.teamcode.scoring.IntakeDipCounter;
import org.firstinspires.ftc.teamcode.match.BallCountHandoff;
import org.firstinspires.ftc.teamcode.robot.FlywheelPair;
import org.firstinspires.ftc.teamcode.robot.JamMonitor;
import org.firstinspires.ftc.teamcode.scoring.CompressionController;
import org.firstinspires.ftc.teamcode.scoring.FireGate;
import org.firstinspires.ftc.teamcode.scoring.ShotAttemptLog;
import org.firstinspires.ftc.teamcode.scoring.MovingShot;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer;
import org.firstinspires.ftc.teamcode.scoring.ServoSettleEstimate;
import org.firstinspires.ftc.teamcode.scoring.ShooterCalibrationStorage;
import org.firstinspires.ftc.teamcode.scoring.ShotLog;
import org.firstinspires.ftc.teamcode.scoring.ShotTable;
import org.firstinspires.ftc.teamcode.scoring.JointShotOptimizer;
import org.firstinspires.ftc.teamcode.scoring.ShotSurface;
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
 * the turret, the Limelight and HIVE targeting; the DRIVER owns the chassis ({@link DriverControls}). The shoot button
 * alone NEVER turns the chassis (Phase 3, R02).
 *
 * <p><b>Driver 1 (PS5)</b>: left stick drive (robot-centric), right stick turn, L1 precision. R2 intake (hold), Cross
 * keeps the intake on, L2 everything backwards. <b>Hold R1 = SHOOT</b>: the flywheel spins, the turret aims, and each
 * ball is fed only when everything is ready. <b>Hold R3 (press the right stick) = CHASSIS ASSIST</b>: only while held,
 * the robot may turn to keep the HIVE in the turret's reach; moving the right stick cancels it at once and it fades
 * out while you drive hard. <b>Hold Square = MANUAL SHOT</b> (vision down): fires when the flywheel is at speed,
 * without needing a target. Triangle: pre-spin on/off. Circle: CANCEL (no new feed until you let go) + flywheel off.
 * D-pad up: turret auto aim on/off. D-pad down: straight-line hold. D-pad right: ball type (only without the colour
 * sensor; automatic shots need a chosen type). Create + Circle: EMERGENCY STOP of turret + ball path + flywheel
 * (again to release). INIT: Square BLUE, Circle RED, Triangle = "turret is on its centre mark" (CR turret).
 * Create + D-pad left: confirm the centre again (refused while moving/powered). Pit: Create + Square forgets driver
 * 2's corrections, Create + D-pad up/down lead. One driver: hold Options, then D-pad up/down = "I count one more /
 * one fewer ball" (same as driver 2's; Options blocks the D-pad up/down toggles while held).
 *
 * <p><b>Driver 2 (optional)</b>: push the LEFT STICK sideways = driver 2 takes the turret (MANUAL, 2 rumbles); left stick
 * turns it, D-pad L/R nudges, hold Cross centres, right stick trims the hood, R1 (either driver) = manual shot.
 * Triangle = give the turret back to auto aim (or take it without moving it). Share: EMERGENCY STOP of turret + ball
 * path + flywheel (again to release; also clears a turret stall). Options + D-pad up/down: "I count N balls in the
 * robot" (inventory). Otherwise calls each shot for the log and the trims: Cross made, Circle missed, D-pad up long,
 * down short, left/right.
 *
 * <p>Rumble (rate limited): ready, release evidence (NOT a score), approaching a turret limit, target reacquired,
 * vision lost, jam/fault.
 */
@TeleOp(name = "BIOBUZZ Match", group = "Competition")
public final class BioBuzzMatchTeleOp extends OpMode {
    private static final double MANUAL_MAX_DEG_PER_SEC = 120;

    private final DcMotor[] drive = new DcMotor[4];
    private DcMotor intake, transfer, feeder;
    private FlywheelPair flywheel;
    private Servo hood, compression;
    private VoltageSensor battery;
    private BallColorSensor color;
    private TurretSystem turret;
    private MatchOdometry odometry;
    private int seenResets;
    /** Camera position resets (idea 3): nudges Pinpoint back after a slip; watches only unless turned on. */
    private org.firstinspires.ftc.teamcode.vision.hive.CameraPoseCorrector poseCheck;
    private int seenSighting;
    private String poseCheckNote = "";
    private final List<String> missing = new ArrayList<String>();

    private MatchSettings settings;
    private MechanismProfiles mech;
    private ShooterCalibrationStorage.Data bench;
    private ShotTable shots;
    private ShotTrim trim;
    private CompressionController comp;
    private ServoSettleEstimate hoodSettle;
    private ScoringSequencer seq;
    private DriverControls controls;
    private final DriverFeedback.Rumble rumble = new DriverFeedback.Rumble();
    private final DriverFeedback.Edge readyEdge = new DriverFeedback.Edge(), limitEdge = new DriverFeedback.Edge(), lostEdge = new DriverFeedback.Edge(),
            seenEdge = new DriverFeedback.Edge(), faultEdge = new DriverFeedback.Edge(), jamEdge = new DriverFeedback.Edge();
    private final FaultDomains faults = new FaultDomains();
    private final BallInventory inventory = new BallInventory();
    /** Setup 7b: automatic count from the intake (or transfer) speed dip, its colour-sensor cross-check, and the slow hold. All OFF by default. */
    private IntakeDipCounter counter;
    private final IntakeCountCheck countCheck = new IntakeCountCheck();
    private BallRetention retention;
    private DcMotorEx counterMotor;
    private boolean counting, stageNow;
    /** Turns the counter off by itself when the counted motor's encoder reads 0 while it runs (no encoder cable). */
    private final org.firstinspires.ftc.teamcode.scoring.EncoderCheck counterEncoder = new org.firstinspires.ftc.teamcode.scoring.EncoderCheck();
    private String counterOff = "";
    private String countStart = "";
    private boolean typeChosen, mechStop, everSeen;
    private double ejectSince = Double.NaN, lastSeenSec = Double.NEGATIVE_INFINITY;
    private JamMonitor transferJam, feederJam;
    private final ShotLog log = new ShotLog();
    private final MovingShot.Config moving = new MovingShot.Config();
    private JointShotOptimizer optimizer;
    private final org.firstinspires.ftc.teamcode.analytics.LoopProfiler profiler = new org.firstinspires.ftc.teamcode.analytics.LoopProfiler("turret+vision", "drive", "shooter", "helpers");
    private final org.firstinspires.ftc.teamcode.analytics.ThroughputMonitor throughput = new org.firstinspires.ftc.teamcode.analytics.ThroughputMonitor();
    /** Worlds W01/W02: match clock cues and the rough tip count (advice only; neither blocks or fires a shot). */
    private final org.firstinspires.ftc.teamcode.match.MatchClock clock = new org.firstinspires.ftc.teamcode.match.MatchClock(new org.firstinspires.ftc.teamcode.match.MatchClock.Config());
    private final org.firstinspires.ftc.teamcode.scoring.TipCounter tips = new org.firstinspires.ftc.teamcode.scoring.TipCounter(new org.firstinspires.ftc.teamcode.scoring.TipCounter.Config());
    private final org.firstinspires.ftc.teamcode.analytics.MatchLog matchLog = new org.firstinspires.ftc.teamcode.analytics.MatchLog(String.valueOf(System.currentTimeMillis() / 1000), 1800, 9000, 4000);
    private JointShotOptimizer.Plan plan = new JointShotOptimizer.Plan();
    private double lastRpm = Double.NaN;
    /** Moving shots M4/M5: the last check before a feed, robot acceleration, and the attempt log (see doc/MOVING_SHOTS.md). */
    private final FireGate gate = new FireGate(new FireGate.Config());
    private final FireGate.Motion motion = new FireGate.Motion();
    private FireGate.Output gateOut = new FireGate.Output();
    private final ShotAttemptLog attempts = new ShotAttemptLog(6000, 0.1);
    private final String attemptsFile = "biobuzz_shotlog_attempts_" + System.currentTimeMillis() / 1000 + ".csv";
    private volatile boolean writing;

    private BallType ball = BallType.POLLEN;
    private boolean keepSpinning, spinSuppressed, latch, holdOn = true, tracking = true, manual, turretStop;
    private double hoodTrim, lastSec, lastTurnSec, lastRumble, lastCall = -1, holdHood = Double.NaN, holdRpm = Double.NaN, feedStart = Double.NaN;
    private double range = 60, lastShotRange = 60, loopAvg, loopMax;
    /** MANUAL bulk reads, or null for AUTO. beginLoop() first thing in init_loop, start and loop. */
    private org.firstinspires.ftc.teamcode.robot.HubBulkCache bulk;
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
        ScoringSequencer.Config sc = new ScoringSequencer.Config();
        mech.applyTo(sc);
        seq = new ScoringSequencer(sc);
        inventory.capacity = mech.capacity;
        controls = new DriverControls(DriverControls.Prefs.fromText(BringUpStorage.read(DriverControls.Prefs.FILE)));
        holdOn = controls.prefs().headingHoldDefault;
        rumble.enabled = controls.prefs().rumble;
        bench = ShooterCalibrationStorage.load();
        shots = MatchSettings.shots();
        trim = ShotTrimStorage.load();
        // One bulk read per hub per loop (MANUAL, cleared at the top of init_loop / start / loop), or AUTO if saved off.
        if (settings.manualBulkReads) bulk = org.firstinspires.ftc.teamcode.robot.BulkReads.manual(hardwareMap);
        else org.firstinspires.ftc.teamcode.robot.BulkReads.auto(hardwareMap);

        String[] names = {PedroConstants.FRONT_LEFT_MOTOR, PedroConstants.BACK_LEFT_MOTOR, PedroConstants.FRONT_RIGHT_MOTOR, PedroConstants.BACK_RIGHT_MOTOR};
        boolean[] reversed = DriveDirections.reversed();
        for (int i = 0; i < 4; i++) drive[i] = motor(names[i], reversed[i], true);
        intake = motor(mech.intake.deviceName, false, true);
        transfer = motor(mech.transfer.deviceName, false, true);
        String bc = BringUpStorage.read(IntakeDipCounter.FILE);
        counter = new IntakeDipCounter(IntakeDipCounter.Config.fromText(bc));
        retention = new BallRetention(BallRetention.Config.fromText(bc));
        retention.config().limit = mech.capacity > 0 ? Math.min(4, mech.capacity) : 4;   // G407: never more than 4
        IntakeDipCounter.Config cc = counter.config();
        DcMotor counted = cc.motor == IntakeDipCounter.Motor.TRANSFER ? transfer : intake;
        counterMotor = counted instanceof DcMotorEx ? (DcMotorEx) counted : null;
        counting = cc.enabled && cc.tuned && cc.problems().isEmpty() && counterMotor != null;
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
        org.firstinspires.ftc.teamcode.vision.hive.CameraPoseCorrector.Config pc = new org.firstinspires.ftc.teamcode.vision.hive.CameraPoseCorrector.Config();
        pc.enabled = settings.cameraPoseResets;
        poseCheck = new org.firstinspires.ftc.teamcode.vision.hive.CameraPoseCorrector(pc);
        comp = new CompressionController(settings.compression(bench));
        hoodSettle = new ServoSettleEstimate(settings.hoodFullMoveSec, 0.05);
        transferJam = new JamMonitor(jamConfig(mech.transfer.stallAmps));
        feederJam = new JamMonitor(jamConfig(mech.feeder.stallAmps));
        moving.ballSpeedInPerSec = settings.ballSpeedInPerSec;
        moving.releaseDelaySec = settings.releaseDelaySec;
        moving.muzzleForwardIn = settings.muzzleForwardIn;
        moving.scale = settings.leadScale;
        moving.maxValidatedSpeedInPerSec = settings.maxMovingShotInPerSec;
        // GameScope: this event has NO shooting while moving, whatever an old settings file says.
        if (!org.firstinspires.ftc.teamcode.match.GameScope.MOVING_SHOTS_ALLOWED) settings.movingShots = false;
        // Pollen only: every ball is pollen, no need to pick a type with the D-pad.
        if (org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY) { ball = BallType.POLLEN; typeChosen = true; }
        // Tune: Everything (moving-shot learning) turns moving shots on for its own run only; never in a match.
        boolean movingOn = org.firstinspires.ftc.teamcode.match.GameScope.MOVING_SHOTS_ALLOWED
                && (settings.movingShots || org.firstinspires.ftc.teamcode.match.TuneSession.movingShots());
        if (org.firstinspires.ftc.teamcode.match.TuneSession.movingShots() && Double.isFinite(org.firstinspires.ftc.teamcode.match.TuneSession.maxSpeedInPerSec()))
            moving.maxValidatedSpeedInPerSec = org.firstinspires.ftc.teamcode.match.TuneSession.maxSpeedInPerSec();
        optimizer = new JointShotOptimizer(new JointShotOptimizer.Config(), shots, ShotSurface.fromCsv(BringUpStorage.read(ShotSurface.FILE)));
        copyMoving();
        optimizer.benchFallback(bench.pollenRpm, bench.nectarRpm, bench.hoodPosition);
        // Moving shots: all OFF unless Setup 9 turned them on (then the virtual target, flight times and the gate).
        optimizer.config().virtualTarget = movingOn;
        optimizer.config().flights = MatchSettings.flightTimes();
        optimizer.config().combinedValidated = settings.movingCombinedOk;
        gate.config().movingShots = movingOn;
        gate.config().maxAccelInPerSec2 = settings.maxShotAccelInPerSec2;
        gate.config().manualWrongWayDeg = settings.manualWrongWayDeg;
    }

    private void copyMoving() {
        MovingShot.Config m = optimizer.config().moving;
        m.ballSpeedInPerSec = moving.ballSpeedInPerSec; m.releaseDelaySec = moving.releaseDelaySec; m.muzzleForwardIn = moving.muzzleForwardIn;
        m.scale = moving.scale; m.maxValidatedSpeedInPerSec = moving.maxValidatedSpeedInPerSec; m.maxValidatedYawDegPerSec = moving.maxValidatedYawDegPerSec;
    }

    private static JamMonitor.Config jamConfig(double amps) { JamMonitor.Config c = new JamMonitor.Config(); c.stallAmps = amps; return c; }

    @Override public void init_loop() {
        if (bulk != null) bulk.beginLoop();
        double now = getRuntime();
        MatchSetup.pickFromGamepad(gamepad1.x, gamepad1.b);
        turret.initLoop(now);
        if (edge(30, gamepad1.y || gamepad1.back)) centreNote = turret.confirmCentre(now);   // Triangle or Create (Create = same as the auto)
        odometry.update(now);
        telemetry.addLine("Nothing moves until START.");
        telemetry.addData("ALLIANCE: Square = BLUE, Circle = RED", MatchSetup.alliance());
        double pickedMin = MatchSetup.minutesSincePick();
        if (Double.isFinite(pickedMin) && pickedMin > 10)
            telemetry.addData(">>> ALLIANCE CHECK", "picked %.0f min ago: press Square/Circle again for THIS match", pickedMin);
        // Direction check (wrong-way shots): turn the robot / turret LEFT by hand and both numbers must go UP.
        double turretNow = turret.lastMeasurement().usable() ? turret.lastMeasurement().angleDeg : Double.NaN;
        telemetry.addData("Direction check", "heading %.0f, turret %.0f: turn each LEFT by hand, both must go UP",
                odometry.poseHeadingDeg(), turretNow);
        telemetry.addData("Moving shots", settings.movingShots ? String.format(Locale.US, "ON (up to %.0f in/s, accel %.0f)", settings.maxMovingShotInPerSec, settings.maxShotAccelInPerSec2)
                : "OFF: stop the robot to shoot (R1 waits until it is still)");
        if (org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY) telemetry.addData("Balls", "POLLEN ONLY (every ball is treated as pollen)");
        telemetry.addData("Driver 2 (optional)", "push LEFT STICK sideways = take the turret, Triangle = give it back");
        if (turret.needsCentreConfirm()) telemetry.addLine(">>> TURRET ON ITS CENTRE MARK, then press CREATE (or Triangle) <<<");
        if (!turret.pairingStatus().isEmpty()) telemetry.addData("Turret angle", turret.pairingStatus());
        if (!centreNote.isEmpty()) telemetry.addData("Turret centre", centreNote);
        telemetry.addData("Turret", turret.setup().describe());
        telemetry.addData("Ball counter", counting ? counter.config().motor.name().toLowerCase(Locale.US) + " dip counting ON (Setup 7b)" : "off (manual count: Options + D-pad up/down)");
        if (retention.config().enabled) telemetry.addData("Ball hold", String.format(Locale.US, "ON at %.0f %% with 1..%d balls counted", retention.config().holdPower * 100, retention.config().limit - 1));
        telemetry.addData("Missing", missing.isEmpty() ? "nothing" : missing.toString());
        telemetry.addData("Not set up yet", notTuned());
        telemetry.addData("Ball path", mech.describeArchitecture(feeder != null));
        telemetry.addData("Turret travel", turret.setup().travelDescribe());
        telemetry.addData("Chassis assist", controls.assistAvailable() ? "hold R3 (" + controls.prefs().assistButton + "); R1 alone never turns the robot" : "OFF in driver prefs");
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
        if (bulk != null) bulk.beginLoop();
        turret.start();
        if (settings.servosDone) for (Servo s : new Servo[]{hood, compression}) if (s instanceof PwmControl) ((PwmControl) s).setPwmEnable();
        lastSec = getRuntime();
        clock.start(lastSec);
        tips.reset("START");
        if (counting) {
            int fromAuto = BallCountHandoff.take(10);
            if (fromAuto >= 0) { inventory.setKnown(fromAuto, "from auto"); countStart = fromAuto + " from auto"; }
            else countStart = "count unknown: Options + D-pad up/down sets it";
            countCheck.reset(inventory.knownCount(), false);
        }
        BallCountHandoff.clear();
    }

    @Override public void loop() {
        if (bulk != null) bulk.beginLoop();
        double now = getRuntime(), dt = Math.max(0.001, now - lastSec);
        lastSec = now;
        loopAvg += 0.05 * (dt - loopAvg);
        loopMax = Math.max(loopMax * 0.995, dt);
        odometry.update(now);
        motion.update(now, odometry.speedForward(), odometry.speedLeft(), odometry.poseHeadingDeg(), odometry.yawRateDeg());
        boolean stop1 = edge(32, gamepad1.back && gamepad1.b), stop2 = edge(23, gamepad2.back);
        if (stop1 || stop2) setStop(!mechStop);
        profiler.loopStart(now);
        profiler.begin(0); turretLoop(now, dt); profiler.end(0);
        profiler.begin(1); driveLoop(now); profiler.end(1);
        profiler.begin(2); shooterLoop(now, dt); profiler.end(2);
        profiler.begin(3); helperLoop(now); faultLoop(); rumbleLoop(now); profiler.end(3);
        recordLoop(now, dt);
        clockLoop(now);
        telemetry.addData("Alliance", MatchSetup.alliance() == AllianceColor.UNKNOWN ? "NOT PICKED: the turret targets nothing (pick it in the auto INIT)" : MatchSetup.alliance());
        telemetry.addData("Loop", "%s | %.0f ms avg, worst %.0f | hub reads %s", profiler.describe(), loopAvg * 1000, loopMax * 1000, bulk != null ? "once per loop" : "AUTO");
        if (flywheel != null) telemetry.addData("Battery", "%.1f V | flywheel compensation %s", flywheel.getBatteryVolts(),
                org.firstinspires.ftc.teamcode.robot.FlywheelPair.BATTERY_COMP ? String.format(Locale.US, "ON x%.2f", flywheel.getBatteryScale()) : "OFF");
        if (!poseCheckNote.isEmpty()) telemetry.addData("Camera vs Pinpoint", poseCheckNote);
        telemetry.addData("Throughput", throughput.describe());
        String advice = org.firstinspires.ftc.teamcode.analytics.ZoneAdvisor.advise(range, optimizer.envelope(out.ball != null ? out.ball : ball), aim.turretDeg,
                turret.setup().continuous() ? turret.setup().effectiveControl().softMaxDeg : 60);
        if (!advice.isEmpty()) telemetry.addData("Position tip", advice);
        if (!missing.isEmpty()) telemetry.addData("MISSING", missing);
        if (!note.isEmpty()) telemetry.addLine(note);
    }

    @Override public void stop() {
        // Back to AUTO: whatever runs next on these hubs (Tune: Everything's next step) never sees a stale cache.
        if (bulk != null) { org.firstinspires.ftc.teamcode.robot.BulkReads.auto(hardwareMap); bulk = null; }
        for (DcMotor m : drive) set(m, 0);
        set(intake, 0); set(transfer, 0); set(feeder, 0);
        if (flywheel != null) flywheel.setPower(0);
        if (turret != null) turret.stop();
        if (log.size() > 0) BringUpStorage.write("biobuzz_shotlog_" + System.currentTimeMillis() / 1000 + ".csv", log.toCsv());
        if (attempts.size() > 0) {
            long until = System.currentTimeMillis() + 500;   // let a background save finish first, so it cannot overwrite this one
            while (writing && System.currentTimeMillis() < until) Thread.yield();
            BringUpStorage.write(attemptsFile, attempts.toCsv());
        }
        if (matchLog.samples() > 0) BringUpStorage.write("biobuzz_log_" + matchLog.matchId() + ".csv", matchLog.toCsv());
    }

    /**
     * R18: bounded in-memory record (written once in stop()); R16: where the time between shots goes. The pose row is
     * every loop (for replay), the sample row ~10 Hz or on a release.
     */
    private void recordLoop(double now, double dt) {
        if (out.shotReleased) {
            releases++;
            lastRelease = new double[]{now, odometry.speedForward(), odometry.speedLeft(),
                    Double.isFinite(aim.target.turretAngleDeg) ? aim.target.turretAngleDeg : aim.turretDeg, range, plan.moving && plan.allowed ? 1 : 0, plan.aimLeftDeg};
        }
        throughput.update(now, out.state.name(), out.waitingFor, gamepad1.right_bumper || gamepad1.x, out.shotReleased);
        matchLog.pose(now, odometry.x(), odometry.y(), odometry.poseHeadingDeg(), aim.turretDeg);
        if (turret.lastFrameNew()) matchLog.frame(turret.lastCaptureSec(), turret.lastFrameId(), now, turret.lastFrame());
        if (matchLog.sampleDue(now, out.shotReleased)) {
            matchLog.sample(now, new double[]{now, odometry.x(), odometry.y(), odometry.poseHeadingDeg(), odometry.speedForward(), odometry.speedLeft(), odometry.yawRateDeg(),
                    aim.turretDeg, aim.turretVelDegPerSec, aim.wantDeg, aim.target.ageSec, range, aim.target.bearingSigmaDeg,
                    plan.rpm, plan.hood, plan.aimLeftDeg, plan.allowed ? 1 : 0, lastRpm, battery == null ? Double.NaN : battery.getVoltage(), dt * 1000,
                    out.shotReleased ? 1 : 0},
                    new String[]{aim.plan.name(), String.valueOf(aim.target.source), String.valueOf(aim.target.state), out.state.name(), String.valueOf(out.ballState),
                            faults.summary(), String.valueOf(out.releaseEvidence)});
        }
    }

    // ---------------------------------------------------------------- driving
    private void driveLoop(double now) {
        double x = gamepad1.left_stick_x, y = -gamepad1.left_stick_y, turnStick = -gamepad1.right_stick_x;
        double heading = odometry.headingDeg();
        if (edge(4, gamepad1.dpad_down && !gamepad1.back && !gamepad1.options)) { holdOn = !holdOn; hold = null; holdFaults = 0; }
        DriverControls.Input di = new DriverControls.Input();
        di.forward = y; di.left = -x; di.turn = turnStick;
        di.precision = gamepad1.left_bumper;
        di.assistButtonHeld = assistHeld();
        di.assistDegPerSec = aim.chassisDegPerSec;
        di.batteryVolts = battery == null ? Double.NaN : battery.getVoltage();
        di.dt = Math.max(0.001, now - lastDriveSec);
        lastDriveSec = now;
        // Straight-line hold: only when the driver is not turning; any turn input clears it.
        double holdTurn = 0;
        if (controls.shape(turnStick) != 0) { lastTurnSec = now; hold = null; }
        else if (holdOn && now - lastTurnSec > 0.3 && Double.isFinite(heading)) {
            if (hold == null) { hold = new HeadingHold(new HeadingHold.Config()); hold.setTarget(heading); }
            if (controls.shape(x) != 0 || controls.shape(y) != 0) holdTurn = hold.correction(heading);
            else hold.setTarget(heading);
            if (hold.faulted()) {
                hold = null;
                if (++holdFaults >= 4) { holdOn = false; note = "Straight-line hold turned itself off (D-pad down: on)"; }
            }
        }
        di.holdTurn = holdTurn;
        DriverControls.Output d = controls.update(di);
        if (d.assisting) hold = null;
        double[] p = BasicDrive.powers(clip(-d.left), clip(d.forward), clip(d.turn), 1);
        for (int i = 0; i < 4; i++) set(drive[i], p == null ? 0 : p[i] * d.scale);
        telemetry.addData("Drive", "robot-centric | straight hold %s%s%s", holdOn ? "on" : "OFF", d.status.isEmpty() ? "" : " | " + d.status,
                d.assisting ? String.format(Locale.US, " (%.0f deg/s asked)", aim.chassisDegPerSec) : "");
    }

    private double lastDriveSec;

    /** The explicit, HELD chassis-assist modifier (never the shoot button). */
    private boolean assistHeld() {
        String b = controls.prefs().assistButton;
        return "RIGHT_STICK_BUTTON".equals(b) ? gamepad1.right_stick_button : "TOUCHPAD".equals(b) && gamepad1.touchpad;
    }

    private void setStop(boolean on) {
        mechStop = on;
        turretStop = on;
        gamepad2.rumbleBlips(on ? 3 : 1);
        gamepad1.rumbleBlips(on ? 3 : 1);
        if (on) turret.emergencyStop();
        else { turret.clearEmergencyStop(); faults.recover(FaultDomains.Domain.TURRET); }
        note = on ? "EMERGENCY STOP: turret, ball path and flywheel off (driver 2 Share or Create+Circle releases)" : "";
    }

    // ---------------------------------------------------------------- turret
    /** Feed each new clear HIVE sighting to the camera position check; apply its nudge (only when turned on). */
    private void cameraPoseCheck(double now) {
        org.firstinspires.ftc.teamcode.vision.hive.CameraPoseCorrector.Sighting s = turret.targeting().lastSighting();
        if (s == null || s.seq == seenSighting) { if (poseCheckNote.isEmpty()) poseCheckNote = poseCheck.describe(now); return; }
        seenSighting = s.seq;
        double speed = Math.hypot(odometry.speedForward(), odometry.speedLeft());
        org.firstinspires.ftc.teamcode.vision.hive.CameraPoseCorrector.Output o =
                poseCheck.update(s, speed, odometry.yawRateDeg(), turret.lastMeasurement().usable(), odometry.usable(), now);
        if (o.nudgeX != 0 || o.nudgeY != 0) odometry.nudge(o.nudgeX, o.nudgeY);
        poseCheckNote = o.status;
    }

    private void turretLoop(double now, double dt) {
        if (edge(31, gamepad1.back && gamepad1.dpad_left)) centreNote = turret.confirmCentre(now);
        if (edge(5, gamepad1.dpad_up && !gamepad1.back && !gamepad1.options)) tracking = !tracking;
        if (edge(21, gamepad2.y)) { manual = !manual; gamepad2.rumbleBlips(manual ? 2 : 1); }
        // Driver 2 takes the turret just by pushing the LEFT STICK sideways (no button first). Triangle gives it back.
        if (!manual && !mechStop && Math.abs(gamepad2.left_stick_x) > 0.5) { manual = true; gamepad2.rumbleBlips(2); }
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
        TurretSystem.Request r = new TurretSystem.Request();
        r.nowSec = now; r.dt = dt; r.alliance = MatchSetup.alliance();
        r.mode = manual ? (gamepad2.a ? TurretSystem.Mode.HOLD_CENTER : TurretSystem.Mode.MANUAL) : tracking ? TurretSystem.Mode.AUTO : TurretSystem.Mode.HOLD_CENTER;
        r.manualDegPerSec = manualLeft;
        r.leadLeftDeg = Math.toDegrees(trim.aimRad()) + (plan.allowed && plan.moving ? plan.aimLeftDeg : 0);
        r.robotX = odometry.x(); r.robotY = odometry.y(); r.headingDeg = odometry.poseHeadingDeg(); r.localized = odometry.usable();
        r.yawRateDegPerSec = odometry.yawRateDeg(); r.vForwardInPerSec = odometry.speedForward(); r.vLeftInPerSec = odometry.speedLeft();
        if (odometry.resets() != seenResets) { seenResets = odometry.resets(); turret.localizationReset(odometry.poseBeforeReset(), new double[]{0, 0, 0}); poseCheck.forget(); }
        // The driver is turning = the right stick is past the assist override band (R3 clicks deflect it a little).
        r.driverTurning = Math.abs(gamepad1.right_stick_x) > (assistHeld() ? controls.prefs().overrideStick : controls.prefs().deadband);
        r.assistAllowed = assistHeld() && !manual && !mechStop;   // explicit held modifier only; R1 never authorizes it
        r.aimToleranceIn = settings.aimToleranceIn;
        aim = turret.update(r);
        cameraPoseCheck(now);
        if (Double.isFinite(aim.target.tagRangeIn)) range = aim.target.tagRangeIn;
        telemetry.addData("Turret", "%s%s [%s, ff %.0f deg/s]", manual ? "MANUAL (driver 2; Triangle = back to auto) " : tracking ? "AUTO " : "HOLD ", aim.status, aim.plan, aim.targetRateDegPerSec);
        telemetry.addData("Target", aim.target.describe());
        if (!centreNote.isEmpty() && turret.needsCentreConfirm()) telemetry.addData("Turret centre", "NOT CONFIRMED: Create + D-pad left with the turret on its mark");
        if (turret.pairingWarning()) telemetry.addData(">>> Turret angle", turret.pairingStatus());
    }

    /**
     * R13: the joint optimizer picks rpm + hood + moving lead for this ball and distance (Setup 3 table, Setup 8
     * surface, MovingShot kinematics). Called once per loop in the shooter step; the turret uses last loop's lead.
     */
    private JointShotOptimizer.Plan shotPlan(BallType type) {
        JointShotOptimizer.Request q = new JointShotOptimizer.Request();
        q.type = type;
        boolean hasPivot = Double.isFinite(aim.target.horizontalIn) && aim.target.horizontalIn > 1;
        q.rangeIn = hasPivot ? aim.target.horizontalIn : range;
        q.tableScale = hasPivot && Double.isFinite(range) ? range / aim.target.horizontalIn : 1;
        q.turretDeg = aim.turretDeg; q.turretVelDegPerSec = aim.turretVelDegPerSec;
        boolean stillOnly = !org.firstinspires.ftc.teamcode.match.GameScope.MOVING_SHOTS_ALLOWED;
        // Moving shots allowed: the optimizer adds a lead for the robot's motion. Not allowed: plan a standing-still shot.
        if (settings.odometryDone && !stillOnly) { q.vForward = odometry.speedForward(); q.vLeft = odometry.speedLeft(); q.yawRateDegPerSec = odometry.yawRateDeg(); }
        q.pivotForwardIn = turret.targeting().calibration().camera.pivotForwardIn;
        q.pivotLeftIn = turret.targeting().calibration().camera.pivotLeftIn;
        q.currentRpm = lastRpm; q.currentHood = holdHood;
        q.rpmScale = trim.rpmScale(range);
        q.bearingSigmaDeg = aim.target.source == org.firstinspires.ftc.teamcode.vision.hive.HiveTargeting.Source.CAMERA ? Double.NaN : aim.target.bearingSigmaDeg;
        q.targetBearingDeg = aim.target.turretAngleDeg;
        JointShotOptimizer.Plan p = optimizer.plan(q);
        // No shooting while moving: an automatic shot waits until the robot is (nearly) still: under 3 in/s and 10 deg/s.
        if (stillOnly && settings.odometryDone && p.allowed
                && (Math.hypot(odometry.speedForward(), odometry.speedLeft()) >= 3 || Math.abs(odometry.yawRateDeg()) >= 10)) {
            p.allowed = false;
            p.why = "STOP TO SHOOT (shooting while moving is off)";
        }
        return p;
    }

    // ---------------------------------------------------------------- shooter, intake, transfer, feeder
    private void shooterLoop(double now, double dt) {
        if (edge(7, gamepad1.dpad_right) && !org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY) { ball = !typeChosen ? BallType.POLLEN : ball == BallType.POLLEN ? BallType.NECTAR : BallType.POLLEN; typeChosen = true; }
        if (edge(10, gamepad1.a && !gamepad1.options)) { latch = !latch; gamepad1.rumbleBlips(latch ? 2 : 1); }
        if (edge(11, gamepad1.y)) { keepSpinning = !keepSpinning; spinSuppressed = false; }
        if (gamepad1.b && !gamepad1.back) { keepSpinning = false; spinSuppressed = true; latch = false; }

        boolean taught = color != null && color.taught(), atStage = false;
        BallType seen = null;
        if (taught) {
            try { color.read(); atStage = color.present(); seen = color.classify(); }
            catch (RuntimeException e) { taught = false; }
        }
        boolean autoShoot = gamepad1.right_bumper && !manual;
        // While driver 2 has the turret, R1 on EITHER controller is a manual shot (fires when the flywheel is at speed).
        boolean manualShot = (gamepad1.x && !gamepad1.back) || (manual && (gamepad2.right_bumper || gamepad1.right_bumper));
        if (autoShoot || manualShot) spinSuppressed = false;

        boolean staged = taught && atStage || seq.latchedBall() != null;
        if (atStage) inventory.stageSeesBall();
        boolean collecting = gamepad1.right_trigger > 0.3 || latch;
        if (collecting && !counting && !(taught && atStage)) inventory.collected();   // with the dip counter on, each ball is counted instead
        stageNow = taught && atStage;
        if (gamepad1.left_trigger > 0.3) { if (Double.isNaN(ejectSince)) ejectSince = now; else if (now - ejectSince > 1.0) { inventory.ejected(); countCheck.reset(-1, false); } } else ejectSince = Double.NaN;
        boolean flywheelWanted = !spinSuppressed && (keepSpinning || autoShoot || manualShot || (mech.autoSpinWhenStaged && staged));

        // Shot settings for the latched ball and distance; frozen while a ball goes in.
        BallType b = out.ball;
        BallType forSettings = b != null ? b : ball;   // hood/rpm need a value; automatic shots are blocked while unknown
        plan = shotPlan(forSettings);
        double targetRpm = Double.isFinite(plan.rpm) ? plan.rpm : (forSettings == BallType.POLLEN ? bench.pollenRpm : bench.nectarRpm) * trim.rpmScale(range);
        double hoodPos = Math.max(0, Math.min(1, (Double.isFinite(plan.hood) ? plan.hood : bench.hoodPosition) + (manual ? hoodTrim : 0)));
        // R16: no rpm chatter from a noisy distance: small changes (under 1.5 %) keep the current setpoint.
        if (!out.freezeShotSettings && Double.isFinite(holdRpm) && Math.abs(targetRpm - holdRpm) < 0.015 * holdRpm) targetRpm = holdRpm;
        if (out.freezeShotSettings && Double.isFinite(holdRpm)) { targetRpm = holdRpm; hoodPos = holdHood; } else { holdRpm = targetRpm; holdHood = hoodPos; }
        if (settings.servosDone && hood != null) hood.setPosition(hoodSettle.command(hoodPos, now));
        comp.select(forSettings, out.compressionShoot ? CompressionController.Step.SHOOT : CompressionController.Step.LOAD, now);
        if (settings.servosDone && compression != null && Double.isFinite(comp.commanded())) compression.setPosition(comp.commanded());

        double tpr = bench.ticksPerRev > 0 ? bench.ticksPerRev : 28;
        double rpm = flywheel == null ? Double.NaN : Math.abs(flywheel.getVelocity()) * 60 / tpr;
        ScoringSequencer.Input in = new ScoringSequencer.Input();
        in.nowSec = now;
        in.flywheelEnabled = flywheelWanted;
        in.autoShoot = autoShoot;
        in.manualShoot = manualShot && !autoShoot;
        in.collect = collecting;
        in.cancel = gamepad1.b && !gamepad1.back;
        in.eject = gamepad1.left_trigger > 0.3;
        in.rpm = rpm; in.targetRpm = targetRpm;
        in.batteryVolts = battery == null ? Double.NaN : battery.getVoltage();
        in.stageSensor = taught; in.ballAtStage = atStage; in.sensedType = seen; in.fallbackType = ball; in.fallbackExplicit = typeChosen;
        in.knownBalls = inventory.knownCount();
        in.compSetFor = comp.setFor();
        in.hoodCalibrated = settings.servosDone && hood != null;
        in.architecture = mech.architecture;
        in.feederPresent = feeder != null;
        in.compCalibrated = comp.calibrated(); in.compReady = comp.ready(now);
        in.hoodReady = settings.servosDone && hood != null && hoodSettle.ready(now);
        String domainBlock = faults.autoShotBlocker();
        FireGate.Output autoGate = gate.check(gateInput(false));
        FireGate.Output manualGate = gate.check(gateInput(true));
        gateOut = manualShot && !autoShoot ? manualGate : autoGate;
        in.aimOk = aim.aimOk && plan.allowed && domainBlock.isEmpty() && autoGate.ok;
        in.aimWhy = !aim.aimOk ? aim.aimWhy : !plan.allowed ? plan.why : !domainBlock.isEmpty() ? domainBlock : autoGate.why;
        // M4: a manual shot the wrong-way guard refuses is not fed (the flywheel keeps spinning).
        if (in.manualShoot && !manualGate.ok) in.manualShoot = false;
        in.jamFault = transferJam.state() == JamMonitor.State.FAULT || feederJam.state() == JamMonitor.State.FAULT;
        in.estop = mechStop;
        out = seq.update(in);
        if (out.shotReleased) { inventory.released(); tips.released(out.ball); }
        tips.hive(aim.target.state, aim.target.stateFresh);

        if (flywheel != null) { if (out.flywheelOn && !mechStop) flywheel.setVelocity(targetRpm * tpr / 60); else flywheel.setPower(0); }
        boolean feeding = out.state == ScoringSequencer.State.FEED_ONE_BALL;
        if (feeding && Double.isNaN(feedStart)) feedStart = now;
        double tAmps = current(transfer, mech.transfer.stallAmps), fAmps = current(feeder, mech.feeder.stallAmps);
        double tw = out.transfer, fw = out.feeder;
        boolean dedicated = mech.architecture == ScoringSequencer.Architecture.DEDICATED_FEEDER;
        if (!in.eject && !mechStop) {
            tw = transferJam.update(tw, tAmps, atStage, !dedicated && feeding, now);
            fw = feederJam.update(fw, fAmps, atStage, dedicated && feeding, now);
        }
        if (mechStop) { tw = 0; fw = 0; }
        double intakeCmd = mechStop ? 0 : out.intake;
        // Slow inward hold (OFF by default): only with a known count of 1..3, never while shooting, L2 or e-stop.
        if (retention.config().enabled) intakeCmd = retention.intake(intakeCmd, in.eject, autoShoot || manualShot || feeding, mechStop, inventory.knownCount());
        set(intake, mech.intake.output(intakeCmd, 0.02));
        set(transfer, mech.transfer.output(tw, 0.02));
        set(feeder, mech.feeder.output(fw, 0.02));
        if (counting) countLoop(now, collecting, in.eject, feeding || autoShoot || manualShot, tw, taught, atStage);
        else if (!counterOff.isEmpty()) telemetry.addData("Ball counter", counterOff);
        lastRpm = rpm;
        if (out.shotReleased) logShot(now, rpm, targetRpm, hoodPos, plan);
        attemptLoop(now, rpm, targetRpm, autoShoot, manualShot);
        if ((autoShoot || manualShot) && !gateOut.ok) telemetry.addData(gateOut.wrongWay ? ">>> MANUAL SHOT BLOCKED" : "Moving-shot gate", gateOut.why);
        shotReadyNow = out.ready;
        releasedNow = out.shotReleased;

        telemetry.addData("Shooter", out.status);
        if (!out.waitingFor.isEmpty() && (autoShoot || manualShot)) telemetry.addData("BLOCKED", "%s -> %s", out.waitingFor, DriverFeedback.hint(out.waitingFor));
        telemetry.addData("Balls", "%s | %s", inventory.describe(), out.ballState);
        if (retention.config().enabled) telemetry.addData("Ball hold", retention.why());
        telemetry.addData("Flywheel", "%.0f / %.0f rpm%s", Double.isFinite(rpm) ? rpm : 0, targetRpm, out.flywheelOn ? "" : " (off)");
        telemetry.addData("Ball", "%s%s", b == null ? "TYPE UNKNOWN" : b, !taught ? (typeChosen ? "  (chosen, no colour sensor)" : "  NO COLOUR SENSOR: D-pad right picks the type") : atStage ? "  STAGED" : "");
        telemetry.addData("Compression", comp.describe(now));
        telemetry.addData("Hood", "%.3f %s", hoodPos, hoodSettle.ready(now) ? "(settled, ESTIMATED)" : "(moving, ESTIMATED)");
        telemetry.addData("Jams", "transfer %s | feeder %s", transferJam.describe(), feeder == null ? "not fitted" : feederJam.describe());
        telemetry.addData("Shot plan", plan.describe());
    }

    private double current(DcMotor m, double stallAmps) {
        if (!Double.isFinite(stallAmps) || !(m instanceof DcMotorEx)) return Double.NaN;   // not read unless used (loop time)
        try { return ((DcMotorEx) m).getCurrent(CurrentUnit.AMPS); } catch (RuntimeException e) { return Double.NaN; }
    }

    private void logShot(double now, double rpm, double targetRpm, double hoodPos, JointShotOptimizer.Plan mv) {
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

    /** Setup 7b counter: one ball per speed dip while the driver collects, never above the 4-ball limit. */
    private void countLoop(double now, boolean collecting, boolean eject, boolean shooting, double transferCmd, boolean taught, boolean atStage) {
        boolean onTransfer = counter.config().motor == IntakeDipCounter.Motor.TRANSFER;
        double cmd = mechStop ? 0 : onTransfer ? transferCmd : out.intake;
        boolean suppress = !collecting || eject || mechStop || (onTransfer && shooting);
        double speed;
        try { speed = counterMotor.getVelocity(); } catch (RuntimeException e) { speed = Double.NaN; }
        counterEncoder.minPower = counter.config().minPower;
        if (counterEncoder.update(now, cmd, speed)) {
            // No encoder (or it stopped reading): run without a count, exactly as with the counter off.
            counting = false;
            inventory.setUnknown("ball counter off: no encoder reading");
            counterOff = "OFF by itself: the " + counter.config().motor.name().toLowerCase(Locale.US) + " encoder reads 0 while running (manual count: Options + D-pad up/down)";
            return;
        }
        int limit = retention.config().limit;
        if (counter.update(now, cmd, speed, suppress) && inventory.entered(limit)) countCheck.entered();
        if (taught && countCheck.stage(now, atStage)) inventory.entered(limit);
        telemetry.addData("Ball counter", "%s%s%s", counter.describe(), countCheck.missed() > 0 ? " | colour sensor added " + countCheck.missed() : "",
                countStart.isEmpty() ? "" : " | start: " + countStart);
        if (counter.jamNow()) telemetry.addLine(">>> Intake stalled on a ball (not counted)");
    }

    private void countCorrected() { if (counting) countCheck.reset(inventory.knownCount(), stageNow); }

    // ---------------------------------------------------------------- driver 2 calls the shots
    private void helperLoop(double now) {
        boolean free = now - lastCall > 0.4, called = false;
        if (edge(24, gamepad2.options && gamepad2.dpad_up && !manual)) { BallCountCorrection.up(inventory, "driver 2"); countCorrected(); gamepad2.rumbleBlips(1); }
        if (edge(25, gamepad2.options && gamepad2.dpad_down && !manual)) { BallCountCorrection.down(inventory, "driver 2"); countCorrected(); gamepad2.rumbleBlips(1); }
        // One driver: the same correction on gamepad 1 (hold Options, then D-pad up/down).
        if (edge(33, gamepad1.options && gamepad1.dpad_up && !gamepad1.back)) { BallCountCorrection.up(inventory, "driver 1"); countCorrected(); gamepad1.rumbleBlips(1); }
        if (edge(34, gamepad1.options && gamepad1.dpad_down && !gamepad1.back)) { BallCountCorrection.down(inventory, "driver 1"); countCorrected(); gamepad1.rumbleBlips(1); }
        if (edge(12, gamepad2.a && !gamepad2.options && !manual) && free) { trim.made(); log.outcome("made"); attempts.outcome(now, "made"); called = true; }
        if (edge(13, gamepad2.b && !gamepad2.options && !manual) && free) { trim.missed(); log.outcome("missed"); attempts.outcome(now, "missed"); called = true; }
        if (edge(14, gamepad2.dpad_up && !gamepad2.options && !manual) && free) { trim.shotLong(lastShotRange); log.outcome("long"); attempts.outcome(now, "long"); called = true; }
        if (edge(15, gamepad2.dpad_down && !gamepad2.options && !manual) && free) { trim.shotShort(lastShotRange); log.outcome("short"); attempts.outcome(now, "short"); called = true; }
        if (edge(16, gamepad2.dpad_left && !manual) && free) { trim.shotLeft(); log.outcome("left"); attempts.outcome(now, "left"); called = true; }
        if (edge(17, gamepad2.dpad_right && !manual) && free) { trim.shotRight(); log.outcome("right"); attempts.outcome(now, "right"); called = true; }
        if (called) lastCall = now;
        boolean pit = gamepad1.back;
        if (edge(18, pit && gamepad1.x)) trim.reset();
        if (edge(19, pit && gamepad1.dpad_up)) setLead(0.1);
        if (edge(20, pit && gamepad1.dpad_down)) setLead(-0.1);
        if (trim.takeDirty()) { ShotTrimStorage.save(trim); gamepad2.rumbleBlips(2); } else if (called) gamepad2.rumbleBlips(1);
        telemetry.addData("Corrections", "%s | shots logged %d", trim.describe(), log.size());
        if (manual) telemetry.addData("Manual hood", "%+.2f (driver 2 right stick)", hoodTrim);
    }

    private boolean shotReadyNow, releasedNow;

    private FireGate.Input gateInput(boolean manualShotNow) {
        FireGate.Input g = new FireGate.Input();
        g.manual = manualShotNow;
        g.moving = plan.moving;
        g.localized = odometry.usable() && settings.odometryDone;
        g.cameraTarget = aim.target.source == org.firstinspires.ftc.teamcode.vision.hive.HiveTargeting.Source.CAMERA;
        g.targetAgeSec = aim.target.ageSec;
        g.targetBearingDeg = aim.target.turretAngleDeg;
        g.predictedBearingDeg = aim.target.predictedTurretDeg;
        g.turretDeg = aim.turretDeg;
        g.accelInPerSec2 = motion.accel();
        g.yawAccelDegPerSec2 = motion.yawAccel();
        return g;
    }

    /** M5: about 10 rows a second while a shot button is held, plus every released ball; written off the loop thread. */
    private void attemptLoop(double now, double rpm, double targetRpm, boolean autoShoot, boolean manualShot) {
        boolean trying = autoShoot || manualShot;
        if (attempts.due(now, trying, out.shotReleased)) {
            ShotAttemptLog.Row a = new ShotAttemptLog.Row();
            a.timeSec = now; a.mode = manualShot && !autoShoot ? "MANUAL" : "AUTO";
            a.moving = plan.moving; a.movingOn = settings.movingShots;
            a.speedFwd = odometry.speedForward(); a.speedLeft = odometry.speedLeft(); a.speed = motion.speed(); a.accel = motion.accel();
            a.yawRate = odometry.yawRateDeg(); a.yawAccel = motion.yawAccel(); a.headingDeg = odometry.poseHeadingDeg();
            a.distanceIn = aim.target.horizontalIn; a.effDistanceIn = plan.effectiveRangeIn; a.flightSec = plan.flightSec; a.leadDeg = plan.aimLeftDeg;
            a.turretDeg = aim.turretDeg; a.targetBearingDeg = aim.target.turretAngleDeg; a.predictedBearingDeg = aim.target.predictedTurretDeg;
            a.aimErrDeg = aim.errorDeg; a.targetSrc = String.valueOf(aim.target.source); a.targetAgeMs = aim.target.ageSec * 1000;
            a.rpm = rpm; a.rpmTarget = targetRpm; a.planOk = plan.allowed; a.planWhy = plan.why;
            a.gateOk = gateOut.ok && (manualShot && !autoShoot || aim.aimOk); a.gateWhy = !gateOut.ok ? gateOut.why : manualShot && !autoShoot ? "" : aim.aimWhy;
            a.fired = out.shotReleased;
            attempts.add(a);
        }
        // Save every 5 s while nothing is being fed, on a helper thread so the loop never waits for the file.
        if (!writing && !trying && attempts.flushDue(now, 5)) {
            final String text = attempts.toCsv();
            attempts.flushed(now);
            writing = true;
            Thread t = new Thread(new Runnable() {
                @Override public void run() { try { BringUpStorage.write(attemptsFile, text); } finally { writing = false; } }
            }, "attempt-log");
            t.setDaemon(true);
            t.start();
        }
    }

    /** Fault domains (R04): each one is reported here; telemetry shows the summary. */
    private void faultLoop() {
        boolean driveMissing = false;
        for (DcMotor m : drive) driveMissing |= m == null;
        faults.report(FaultDomains.Domain.DRIVE, driveMissing ? FaultDomains.Level.DEGRADED : FaultDomains.Level.OK, "a drive motor is missing");
        faults.report(FaultDomains.Domain.LOCALIZATION, odometry.usable() ? FaultDomains.Level.OK : FaultDomains.Level.DEGRADED, "Pinpoint not usable: no moving shots / memory");
        faults.report(FaultDomains.Domain.TURRET, turret.faulted() && !mechStop ? FaultDomains.Level.FAULT : FaultDomains.Level.OK, turret.faultWhy());
        faults.report(FaultDomains.Domain.VISION, missing.contains("limelight") ? FaultDomains.Level.DEGRADED : FaultDomains.Level.OK, "no Limelight: manual shots only");
        faults.report(FaultDomains.Domain.FLYWHEEL, flywheel == null ? FaultDomains.Level.FAULT : FaultDomains.Level.OK, "flywheel motor missing");
        boolean pathFault = mech.architecture == ScoringSequencer.Architecture.DEDICATED_FEEDER && feeder == null;
        faults.report(FaultDomains.Domain.BALL_PATH, pathFault ? FaultDomains.Level.FAULT : transfer == null ? FaultDomains.Level.FAULT : FaultDomains.Level.OK,
                pathFault ? "feeder configured but missing" : "transfer motor missing");
        faults.report(FaultDomains.Domain.HOOD_COMP, settings.servosDone && hood != null && comp.calibrated() ? FaultDomains.Level.OK : FaultDomains.Level.DEGRADED,
                "hood/compression not calibrated: manual shots only");
        telemetry.addData("Health", faults.summary());
    }

    /** Rate-limited rumble cues (R02). Never "scored": the robot cannot see that. */
    private void rumbleLoop(double now) {
        boolean[] fired = new boolean[DriverFeedback.Cue.values().length];
        boolean seen = aim.target.source == org.firstinspires.ftc.teamcode.vision.hive.HiveTargeting.Source.CAMERA;
        if (seen) { lastSeenSec = now; }
        fired[DriverFeedback.Cue.REACQUIRED.ordinal()] = seenEdge.rise(seen) && everSeen;
        everSeen |= seen;
        fired[DriverFeedback.Cue.VISION_LOST.ordinal()] = lostEdge.rise(everSeen && now - lastSeenSec > 1.0 && (gamepad1.right_bumper || keepSpinning));
        fired[DriverFeedback.Cue.READY.ordinal()] = readyEdge.rise(shotReadyNow);
        fired[DriverFeedback.Cue.RELEASE_EVIDENCE.ordinal()] = releasedNow;
        fired[DriverFeedback.Cue.APPROACHING_LIMIT.ordinal()] = limitEdge.rise(aim.nearLimit);
        fired[DriverFeedback.Cue.JAM.ordinal()] = jamEdge.rise(transferJam.state() == JamMonitor.State.FAULT || feederJam.state() == JamMonitor.State.FAULT);
        fired[DriverFeedback.Cue.FAULT.ordinal()] = faultEdge.rise(out.state == ScoringSequencer.State.FAULT || turret.faulted());
        DriverFeedback.Cue c = rumble.pick(fired, now);
        if (c != null) gamepad1.rumbleBlips(c.blips);
    }

    /**
     * W01: match clock. Driver 2 always feels the cues; driver 1 when rumble is on in the driver prefs. Runs after the
     * other rumble cues so a clock cue is not overwritten in the same loop.
     */
    private void clockLoop(double now) {
        org.firstinspires.ftc.teamcode.match.MatchClock.Cue cue = clock.update(now);
        if (cue != null) {
            gamepad2.rumbleBlips(cue.blips);
            if (controls.prefs().rumble) gamepad1.rumbleBlips(cue.blips);
        }
        telemetry.addData("Clock", clock.describe(now));
        telemetry.addData("Tip (estimate)", tips.describe());
    }

    private int releases;
    private double[] lastRelease;

    /** Balls released since INIT (read by Tune: Everything). */
    public int releaseCount() { return releases; }

    /**
     * The last release: {time s, robot speed forward in/s, left in/s, turret angle to the HIVE deg (+ left), table
     * distance in, 1 if a compensated moving shot, lead deg}; null before the first.
     */
    public double[] lastRelease() { return lastRelease == null ? null : lastRelease.clone(); }

    /** Lead used from now on, NOT saved (Tune: Everything saves it when the driver keeps it). */
    public void liveLeadScale(double scale) {
        if (!Double.isFinite(scale)) return;
        moving.scale = Math.max(0, Math.min(3, scale));
        if (optimizer != null) copyMoving();
    }

    private void setLead(double change) {
        settings.leadScale = Math.max(0, Math.min(3, settings.leadScale + change));
        moving.scale = settings.leadScale;
        if (optimizer != null) copyMoving();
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
