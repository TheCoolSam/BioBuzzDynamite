package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.auto.FlywheelReadyDetector;
import org.firstinspires.ftc.teamcode.auto.HeadingHold;
import org.firstinspires.ftc.teamcode.auto.SimpleAutoPlan;
import org.firstinspires.ftc.teamcode.auto.SimpleAutoRunner;
import org.firstinspires.ftc.teamcode.auto.SimpleAutoStorage;
import org.firstinspires.ftc.teamcode.match.AllianceColor;
import org.firstinspires.ftc.teamcode.match.MatchSetup;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.pedro.PedroFactory;
import org.firstinspires.ftc.teamcode.pedro.PedroSaved;
import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.robot.BasicDrive;
import org.firstinspires.ftc.teamcode.robot.FlywheelPair;
import org.firstinspires.ftc.teamcode.scoring.ShooterCalibrationStorage;
import org.firstinspires.ftc.teamcode.scoring.ShotTable;
import org.firstinspires.ftc.teamcode.setup.MatchOdometry;
import org.firstinspires.ftc.teamcode.scoring.CompressionController;
import org.firstinspires.ftc.teamcode.setup.MatchSettings;
import org.firstinspires.ftc.teamcode.setup.MechanismProfiles;
import org.firstinspires.ftc.teamcode.setup.TurretSystem;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer;
import org.firstinspires.ftc.teamcode.scoring.ServoSettleEstimate;
import org.firstinspires.ftc.teamcode.test.DashboardTunables;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Simple Auto: leave the wall, shoot the preload, park. Pedro drives once its tuners have been run. Until then a
 * tuned Pinpoint ("BIOBUZZ Tuning") holds heading and distance, and without one the legs are timed.
 * The turret follows the HIVE tag once it has been calibrated. Turret on its centre mark before INIT.
 *
 * <p>Routes (pick with D-pad up/down in INIT, or ROUTE in the Dashboard):
 * 0 leave the zone, 1 shoot the preload then park, 2 preload + pickup + second shot + park.
 * X = blue, B = red in INIT. Blue mirrors every strafe.
 *
 * <p>Everything tunable is in the Dashboard panel "Simple Auto". Press OPTIONS to save the auto-specific
 * values to the Control Hub (they survive INIT, STOP and power cycles). Shooter values come from the
 * bench tuner's saved file, so tune the shooter on the bench first.
 *
 * <p>Safety: B stops everything and latches. The auto ends all outputs before 30 s. If time is short
 * it abandons shooting and parks.
 *
 * <p>NOTHING here has been run on the real robot. Verify wheel directions, then mechanism directions,
 * with the robot on blocks, before the first floor run (see doc/SIMPLE_AUTO_GUIDE.md).
 */
public abstract class BioBuzzSimpleAuto extends OpMode {
    /** Route this OpMode always runs (0 leave + park, 1 preload shot + park); -1 = pick in INIT. */
    protected abstract int fixedRoute();

    /** No-shot auto: works without the shooter or the Limelight. */
    @Autonomous(name = "BIOBUZZ Auto: Leave + Park", group = "Competition", preselectTeleOp = "BIOBUZZ Match")
    public static final class LeavePark extends BioBuzzSimpleAuto { @Override protected int fixedRoute() { return 0; } }

    /**
     * Preload shot, then park, on the fixed path in {@link org.firstinspires.ftc.teamcode.auto.DesignedPreloadPath}
     * (nothing to set in INIT but the alliance and the preload). The shot only happens when the flywheel is at speed, the
     * compression has had time to arrive, and a valid, locked CELL of our alliance is within AIM_TOLERANCE_DEG (or the
     * armed fixed-spot shot); otherwise it is skipped and the robot still parks.
     */
    @Autonomous(name = "BIOBUZZ Auto: Preload + Park", group = "Competition", preselectTeleOp = "BIOBUZZ Match")
    public static final class PreloadPark extends BioBuzzSimpleAuto { @Override protected int fixedRoute() { return SimpleAutoPlan.ROUTE_DESIGNED; } }

    /** True when this run drives the pre-designed path (no distances set in INIT). */
    private boolean designed() { return Math.round(route.v()) == SimpleAutoPlan.ROUTE_DESIGNED; }

    private static final PwmControl.PwmRange AXON_PWM_RANGE = new PwmControl.PwmRange(500, 2500, 20000);
    private static final String[] ROUTE_NAMES = {"0 LEAVE ONLY", "1 PRELOAD SHOT + PARK", "2 PRELOAD + PICKUP + SECOND SHOT + PARK", "3 DESIGNED PRELOAD PATH"};

    // ---------------------------------------------------------------- tunables
    private final DashboardTunables dash = new DashboardTunables("Simple Auto");
    private final Map<String, DashboardTunables.Num> persistNums = new LinkedHashMap<String, DashboardTunables.Num>();
    private final Map<String, DashboardTunables.Flag> persistFlags = new LinkedHashMap<String, DashboardTunables.Flag>();

    private DashboardTunables.Num num(String name, double def, boolean persist) {
        DashboardTunables.Num n = dash.num(name, def);
        if (persist) persistNums.put(name, n);
        return n;
    }

    private DashboardTunables.Flag flag(String name, boolean def, boolean persist) {
        DashboardTunables.Flag f = dash.flag(name, def);
        if (persist) persistFlags.put(name, f);
        return f;
    }

    // Route
    private final DashboardTunables.Num route = num("ROUTE", 0, true);
    private final DashboardTunables.Flag blue = flag("BLUE_ALLIANCE", false, true);
    /**
     * Pit only, robot on blocks: lets the INIT wheel test spin the drive motors. Never saved, always
     * starts OFF, so a stray LB/RB/RT press while lining up at a match cannot move the robot in INIT.
     */
    private final DashboardTunables.Flag pitWheelTest = flag("PIT_WHEEL_TEST", false, false);
    private final DashboardTunables.Num startDelay = num("START_DELAY_SEC", 0.0, true);
    private final DashboardTunables.Num shots = num("SHOTS", 1, true);
    /** KNOWN preload (R04): how many balls the team loaded and their type (0 pollen, 1 nectar). Set in INIT (R1 / R2). */
    private final DashboardTunables.Num preloadCount = num("PRELOAD_COUNT", 1, true);
    private final DashboardTunables.Num preloadType = num("PRELOAD_TYPE", 0, true);
    /** TIMED flywheel readiness (no encoder) is only used when it was characterized on this robot (R12). */
    private final DashboardTunables.Flag timedCharacterized = flag("TIMED_FALLBACK_CHARACTERIZED", false, true);
    // Drive
    private final DashboardTunables.Num drivePower = num("DRIVE_POWER", 0.40, true);
    private final DashboardTunables.Num ipsForward = num("IN_PER_SEC_FORWARD", 30.0, true);
    private final DashboardTunables.Num ipsStrafe = num("IN_PER_SEC_STRAFE", 24.0, true);
    private final DashboardTunables.Num slew = num("SLEW_PER_SEC", 3.0, true);
    private final DashboardTunables.Num shotMoveFwd = num("SHOT_MOVE_FORWARD_IN", 24.0, true);
    private final DashboardTunables.Num shotMoveStrafe = num("SHOT_MOVE_STRAFE_IN", 0.0, true);
    private final DashboardTunables.Num pickupFwd = num("PICKUP_FORWARD_IN", 24.0, true);
    private final DashboardTunables.Num pickupStrafe = num("PICKUP_STRAFE_IN", 0.0, true);
    private final DashboardTunables.Num pickupSettle = num("PICKUP_SETTLE_SEC", 0.3, true);
    private final DashboardTunables.Num parkFwd = num("PARK_FORWARD_IN", 2.0, true);
    private final DashboardTunables.Num parkStrafe = num("PARK_STRAFE_IN", 22.0, true);
    private final DashboardTunables.Flag revFL = flag("REVERSE_FRONT_LEFT", true, true);
    private final DashboardTunables.Flag revBL = flag("REVERSE_BACK_LEFT", true, true);
    private final DashboardTunables.Flag revFR = flag("REVERSE_FRONT_RIGHT", false, true);
    private final DashboardTunables.Flag revBR = flag("REVERSE_BACK_RIGHT", false, true);
    // Heading hold: keeps the robot pointed straight while a leg drives. OFF until you verify the IMU (guide step 2).
    private final DashboardTunables.Flag headingHold = flag("HEADING_HOLD", false, true);
    private final DashboardTunables.Num headingKp = num("HEADING_KP", 0.05, true);
    private final DashboardTunables.Num headingMax = num("HEADING_MAX", 0.60, true);
    private final DashboardTunables.Num headingFaultDeg = num("HEADING_FAULT_DEG", 20.0, true);
    private final DashboardTunables.Flag headingReverse = flag("REVERSE_HEADING", false, true);
    // Control Hub mounting. Each is 0 UP, 1 DOWN, 2 FORWARD, 3 BACKWARD, 4 LEFT, 5 RIGHT.
    private final DashboardTunables.Num imuLogo = num("IMU_LOGO_FACING", 0, true);
    private final DashboardTunables.Num imuUsb = num("IMU_USB_FACING", 2, true);
    // Speed calibration (after a run: type what you measured, then tick APPLY, then press OPTIONS)
    private final DashboardTunables.Num measuredFwd = num("MEASURED_FORWARD_IN", 0.0, false);
    private final DashboardTunables.Num measuredStrafe = num("MEASURED_STRAFE_IN", 0.0, false);
    private final DashboardTunables.Flag applyMeasured = flag("APPLY_MEASURED_SPEEDS", false, false);
    // Shooter (defaults come from the bench tuner's file; not saved here)
    private final DashboardTunables.Flag openLoop = flag("OPEN_LOOP", false, true);
    private final DashboardTunables.Flag useEncoder = flag("USE_ENCODER_FOR_READY", true, true);
    private final DashboardTunables.Num shotPower = num("SHOT_POWER", 0.30, false);
    private final DashboardTunables.Num shotRpm = num("SHOT_RPM", 3000, false);
    private final DashboardTunables.Num kP = num("P", 15.0, false);
    private final DashboardTunables.Num kI = num("I", 15.0, false);
    private final DashboardTunables.Num kD = num("D", 0.0, false);
    private final DashboardTunables.Num kF = num("F", 12.5, false);
    private final DashboardTunables.Num ticksPerRev = num("TICKS_PER_REV", 28.0, false);
    private final DashboardTunables.Num hoodPos = num("HOOD", 0.35, false);
    private final DashboardTunables.Num compressionPos = num("COMPRESSION", 0.30, false);
    private CompressionController comp;
    private String shotGate = "";
    // Shot timing
    private final DashboardTunables.Num minSpinup = num("MIN_SPINUP_SEC", 1.0, true);
    private final DashboardTunables.Num timedSpinup = num("TIMED_SPINUP_SEC", 3.0, true);
    private final DashboardTunables.Num spinupMax = num("SPINUP_MAX_SEC", 4.6, true);
    private final DashboardTunables.Num feedPulse = num("FEED_PULSE_SEC", 0.35, true);
    private final DashboardTunables.Num minRecover = num("MIN_RECOVER_SEC", 0.15, true);
    private final DashboardTunables.Num recoverMax = num("RECOVER_MAX_SEC", 1.5, true);
    // Mechanisms
    private final DashboardTunables.Num feederPower = num("FEEDER_POWER", 1.0, true);
    private final DashboardTunables.Num transferPower = num("TRANSFER_POWER", 1.0, true);
    private final DashboardTunables.Num intakePower = num("INTAKE_POWER", 1.0, true);
    private final DashboardTunables.Flag revFeeder = flag("REVERSE_FEEDER", false, true);
    private final DashboardTunables.Flag revTransfer = flag("REVERSE_TRANSFER", false, true);
    private final DashboardTunables.Flag revIntake = flag("REVERSE_INTAKE", false, true);
    // Fixed-spot preload (Worlds W03). OFF by default; see auto/FixedSpotShot and doc/WORLDS_CODE_IDEAS.md.
    private final DashboardTunables.Flag fixedSpot = flag("FIXED_SPOT_SHOT", false, true);
    /** The CELL the shot spot was measured for: 0 not measured, 1 FAR, 2 AUDIENCE. */
    private final DashboardTunables.Num fixedSpotCell = num("FIXED_SPOT_CELL", 0, true);
    private final DashboardTunables.Num fixedSpotPosTol = num("FIXED_SPOT_POSITION_TOL_IN", 2.0, true);
    private final DashboardTunables.Num fixedSpotHeadingTol = num("FIXED_SPOT_HEADING_TOL_DEG", 2.0, true);
    /** Which CELL the drive team says is up (INIT, L2). Never saved: every INIT starts NOT_SET. */
    private org.firstinspires.ftc.teamcode.auto.FixedSpotShot.Cell upInInit = org.firstinspires.ftc.teamcode.auto.FixedSpotShot.Cell.NOT_SET;
    private org.firstinspires.ftc.teamcode.auto.FixedSpotShot.Verdict fixedVerdict = new org.firstinspires.ftc.teamcode.auto.FixedSpotShot.Verdict();
    private int firstShootIndex = -1;
    // Deadlines
    private final DashboardTunables.Num parkBy = num("PARK_BY_SEC", 25.5, true);
    private final DashboardTunables.Num noNewShotAfter = num("NO_NEW_SHOT_AFTER_SEC", 24.0, true);

    // ---------------------------------------------------------------- hardware
    private final DcMotor[] drive = new DcMotor[4]; // FL, BL, FR, BR
    private final boolean[] appliedReverse = new boolean[4];
    private final boolean[] appliedReverseKnown = new boolean[4];
    private FlywheelPair flywheel;
    private DcMotor intake, transfer;
    /** Feeder: a DC motor ("feeder", optional). Without it the transfer feeds, as at the Dec 5 event. */
    private DcMotor feeder;
    private Servo hood, compression;
    private VoltageSensor battery;
    private IMU imu;
    private int imuLogoApplied = -1, imuUsbApplied = -1;
    private String imuStatus = "not checked";
    private HeadingHold hold;
    private double lastHeadingDeg = Double.NaN;
    private double lastHoldYaw;
    private boolean holdOnPinpoint;
    /** Null until Pedro has been tuned. */
    private Follower follower;
    private String pedroStatus = "";
    private SimpleAutoPlan.Step following;
    private double followStart, targetX, targetY;
    private MatchSettings match;
    private MatchOdometry odometry;
    private TurretSystem turret;
    private TurretSystem.Aim aim = new TurretSystem.Aim();
    /** Velocity mode: the shared ScoringSequencer fires (same interlocks as TeleOp). Open loop: the runner's own timer. */
    private ScoringSequencer seq = new ScoringSequencer(new ScoringSequencer.Config());
    private final org.firstinspires.ftc.teamcode.scoring.BallInventory inventory = new org.firstinspires.ftc.teamcode.scoring.BallInventory();
    private boolean intakeRan;
    private org.firstinspires.ftc.teamcode.setup.BallColorSensor color;
    private org.firstinspires.ftc.teamcode.robot.JamMonitor transferJam, feederJam;
    private double startSec = Double.NaN;
    private ScoringSequencer.Output seqOut = new ScoringSequencer.Output();
    private ServoSettleEstimate hoodSettle;
    private MechanismProfiles mech;
    private ShotTable shotTable;
    private org.firstinspires.ftc.teamcode.scoring.JointShotOptimizer optimizer;
    private org.firstinspires.ftc.teamcode.scoring.JointShotOptimizer.Plan autoPlan = new org.firstinspires.ftc.teamcode.scoring.JointShotOptimizer.Plan();
    /** Last distance to the tag, inches; NaN until one is seen. */
    private double tagRange = Double.NaN;
    private final List<String> hardwareProblems = new ArrayList<String>();

    // ---------------------------------------------------------------- run state
    private MultipleTelemetry multi;
    private String dashStatus = "";
    private String storageStatus = "";
    private String saveStatus = "";
    private final ElapsedTime loopTimer = new ElapsedTime();
    private SimpleAutoRunner runner;
    private FlywheelReadyDetector detector;
    private List<SimpleAutoPlan.Step> runPlan;
    private SimpleAutoRunner.Params runParams;
    private String configError = null;
    private boolean estop;
    private boolean finished;
    private double lastRpm;
    private boolean lastFeed;
    private final List<String> shotLog = new ArrayList<String>();
    private SimpleAutoRunner.Command lastCommand = new SimpleAutoRunner.Command();
    private boolean flywheelWasOn;
    private boolean servosEnabled;
    private double lastPidfSig = Double.NaN;
    private DcMotor.RunMode flywheelMode;
    private double lastFlywheelSetpoint = Double.NaN;
    private boolean prevUp, prevDown, prevOptions, prevLeft, prevRight, prevFwd, prevBack;
    private double lastDt = 0.02;
    private double finishedAt = Double.NaN;
    /** B selects RED in INIT; if it is still held at START it must be released before it can e-stop. */
    private boolean bMustRelease;
    /** Square or Circle was pressed in THIS INIT. Until then the alliance is only the last saved one. */
    private boolean alliancePicked;
    private double lastPickNag = -9;
    private String turretNote = "";

    // ================================================================ lifecycle
    @Override
    public void init() {
        multi = new MultipleTelemetry(telemetry, FtcDashboard.getInstance() != null ? FtcDashboard.getInstance().getTelemetry() : telemetry);

        // Shooter defaults come from the bench tuner's file so bench tuning carries over.
        ShooterCalibrationStorage.Data shooter = ShooterCalibrationStorage.load();
        shotPower.local(shooter.openLoopPower);
        shotRpm.local(shooter.targetRpm);
        kP.local(shooter.p);
        kI.local(shooter.i);
        kD.local(shooter.d);
        kF.local(shooter.f);
        ticksPerRev.local(shooter.ticksPerRev);
        hoodPos.local(shooter.hoodPosition);
        compressionPos.local(shooter.pollenCompression);

        loadSaved();

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

        String[] names = {PedroConstants.FRONT_LEFT_MOTOR, PedroConstants.BACK_LEFT_MOTOR,
                PedroConstants.FRONT_RIGHT_MOTOR, PedroConstants.BACK_RIGHT_MOTOR};
        for (int i = 0; i < 4; i++) {
            drive[i] = motor(names[i]);
            if (drive[i] != null) {
                drive[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                drive[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                drive[i].setPower(0);
            }
        }
        applyDriveDirections();

        try {
            flywheel = FlywheelPair.map(hardwareMap, "flywheel", FlywheelPair.SECOND_NAME);
            flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            flywheel.setPower(0);
            flywheelMode = DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        } catch (Exception e) {
            hardwareProblems.add("flywheel not found");
        }
        match = MatchSettings.load();
        mech = MechanismProfiles.load(match);
        // Setup 7 names, powers, directions and architecture: the SAME ball path as BIOBUZZ Match.
        intake = motor(mech.intake.deviceName);
        transfer = motor(mech.transfer.deviceName);
        ScoringSequencer.Config sc = new ScoringSequencer.Config();
        mech.applyTo(sc);
        seq = new ScoringSequencer(sc);
        inventory.capacity = mech.capacity;
        transferJam = new org.firstinspires.ftc.teamcode.robot.JamMonitor(jam(mech.transfer.stallAmps));
        feederJam = new org.firstinspires.ftc.teamcode.robot.JamMonitor(jam(mech.feeder.stallAmps));
        try { color = new org.firstinspires.ftc.teamcode.setup.BallColorSensor(org.firstinspires.ftc.teamcode.setup.BringUpStorage.colors()); color.initialize(hardwareMap); }
        catch (RuntimeException e) { color = null; }
        feeder = optionalMotor(mech.feeder.deviceName);
        shotTable = MatchSettings.shots();
        // R13: the same joint optimizer as Match; the auto shoots stopped, so it is the stationary, in-envelope table
        // value (or the Setup 8 surface when that has data) - never an extrapolated distance.
        optimizer = new org.firstinspires.ftc.teamcode.scoring.JointShotOptimizer(new org.firstinspires.ftc.teamcode.scoring.JointShotOptimizer.Config(), shotTable,
                org.firstinspires.ftc.teamcode.scoring.ShotSurface.fromCsv(org.firstinspires.ftc.teamcode.setup.BringUpStorage.read(org.firstinspires.ftc.teamcode.scoring.ShotSurface.FILE)));
        turret = new TurretSystem(hardwareMap, MatchSettings.turretSetup(), MatchSettings.hive(), hardwareProblems);
        hoodSettle = new ServoSettleEstimate(match.hoodFullMoveSec, 0.05);
        comp = new CompressionController(match.compression(ShooterCalibrationStorage.load()));
        odometry = new MatchOdometry(hardwareMap, match, hardwareProblems, false);
        hood = servo("hood");
        compression = servo("compression");
        try { battery = hardwareMap.voltageSensor.iterator().next(); } catch (RuntimeException ignored) { }
        try { imu = hardwareMap.get(IMU.class, "imu"); } catch (Exception e) { imu = null; imuStatus = "no device named \"imu\""; }
        applyImuOrientation();

        // Last, so Pedro's Pinpoint and motor settings are the ones that stay.
        pedroStatus = PedroSaved.missing();
        if (pedroStatus.isEmpty()) {
            try { follower = PedroFactory.createSaved(hardwareMap); }
            catch (RuntimeException e) { follower = null; pedroStatus = e.getMessage(); }
        }
        dashStatus = dash.register();
        loopTimer.reset();
        multi.addLine("BIOBUZZ Simple Auto ready. Pick alliance (Square blue / Circle red) and route (D-pad up/down).");
        multi.update();
    }

    @Override
    public void init_loop() {
        // Simple controls on gamepad 1. Held L1 is the pit wheel test (only when PIT_WHEEL_TEST is on).
        boolean lb = gamepad1.left_bumper && pitWheelTest.v();
        if (!lb) {
            if (gamepad1.x) { blue.local(true); alliancePicked = true; }
            if (gamepad1.b) { blue.local(false); alliancePicked = true; }
            if (fixedRoute() < 0 && press(0, gamepad1.a)) route.local(Math.round(route.v()) == 0 ? 1 : 0);   // Cross: shoot preload yes/no
        }
        if (fixedRoute() >= 0) route.local(fixedRoute());
        if (!lb && !designed()) {   // the designed path has no distances to set
            if (press(1, gamepad1.dpad_up)) parkFwd.local(parkFwd.v() + 1);
            if (press(2, gamepad1.dpad_down)) parkFwd.local(Math.max(0, parkFwd.v() - 1));
            double side = blue.v() ? -1 : 1;   // stored as the Red number; Blue mirrors it
            if (press(3, gamepad1.dpad_right)) parkStrafe.local(parkStrafe.v() + side);
            if (press(4, gamepad1.dpad_left)) parkStrafe.local(parkStrafe.v() - side);
            if (press(5, gamepad1.y)) parkStrafe.local(0);                                         // Triangle: no sideways move
        }
        if (!lb) {
            if (press(7, gamepad1.right_bumper)) preloadCount.local((Math.round(preloadCount.v()) + 1) % 4);   // R1: preload count 0..3
            if (!org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY && press(8, gamepad1.right_trigger > 0.5)) preloadType.local(Math.round(preloadType.v()) == 0 ? 1 : 0);   // R2: pollen / nectar
            if (press(9, gamepad1.left_trigger > 0.5)) upInInit = upInInit.next();   // L2: which CELL is up (fixed-spot shot)
        }
        turret.initLoop(getRuntime());
        if (press(6, gamepad1.back)) turretNote = turret.confirmCentre(getRuntime());
        MatchSetup.setAlliance(blue.v() ? AllianceColor.BLUE : AllianceColor.RED);   // carries into TeleOp
        handleSave();

        if (follower == null) {
            applyDriveDirections();
            wheelTest();
        }
        applyImuOrientation();
        odometry.update(getRuntime());

        SimpleAutoPlan.Config cfg = planConfig();
        List<String> problems = SimpleAutoPlan.validate(cfg);
        double strafeNow = parkStrafe.v() * (blue.v() ? -1 : 1);
        boolean shoot = Math.round(route.v()) != 0;

        if (!alliancePicked) {
            multi.addLine("!!! ALLIANCE NOT PICKED: press Square (BLUE) or Circle (RED) !!!");
            multi.addLine("!!! Otherwise the auto runs as " + (blue.v() ? "BLUE" : "RED") + " (last saved) and may park the wrong way !!!");
            if (getRuntime() - lastPickNag > 2) { gamepad1.rumbleBlips(2); lastPickNag = getRuntime(); }
        }
        multi.addLine("=== BIOBUZZ AUTO: set up, then press START ===");
        multi.addData("Alliance", "%s%s   (Square blue, Circle red)", blue.v() ? "BLUE" : "RED", alliancePicked ? "" : " (NOT PICKED, last saved)");
        multi.addData("Shoot preload", "%s%s", shoot ? "YES (only if ready and aimed), then park" : "NO, just leave + park", fixedRoute() < 0 ? "   (Cross)" : "");
        if (shoot) multi.addData("Shot needs", "flywheel at speed, compression %s, the up CELL aimed within %.1f in | turret %s",
                comp.calibrated() ? "ready" : "NOT CALIBRATED: preload will NOT be fired", match.aimToleranceIn, turret.setup().describe() + " (robot may turn up to " + Math.round(chassisAimMaxDeg()) + " deg to face the CELL)");
        if (designed()) {
            multi.addData("Path (fixed, DesignedPreloadPath.java)", org.firstinspires.ftc.teamcode.auto.DesignedPreloadPath.describe(blue.v()));
            multi.addLine("Start: back on the near wall, 3rd tile column from your alliance's base wall, facing the HIVE.");
        } else {
            multi.addData("1. Forward", "%.0f in   (D-pad up/down)", parkFwd.v());
            multi.addData("2. Sideways", "%s   (D-pad left/right, Triangle = 0)",
                    strafeNow == 0 ? "none" : String.format(Locale.US, "%.0f in %s", Math.abs(strafeNow), strafeNow > 0 ? "RIGHT" : "LEFT"));
        }
        multi.addData("Save", "Options   (%s)", saveStatus.isEmpty() ? "not saved: these numbers reset if the app restarts" : saveStatus);
        multi.addLine(follower != null || odometry.usable() ? "Distance: measured by Pinpoint (accurate)"
                : "Distance: TIMED, NOT ACCURATE. Fix: BIOBUZZ Tuning page 2 (push forward, push left).");
        for (String p : problems) multi.addData("PROBLEM", p);
        for (String h : hardwareProblems) multi.addData("HARDWARE", h);
        if (turret.needsCentreConfirm()) multi.addLine(">>> TURRET ON ITS CENTRE MARK, then press CREATE <<<");
        if (!turretNote.isEmpty()) multi.addData("Turret centre", turretNote);
        multi.addData("Turret travel", turret.setup().travelDescribe());
        if (fixedSpot.v() && shoot) {
            org.firstinspires.ftc.teamcode.auto.FixedSpotShot.Cell measured = org.firstinspires.ftc.teamcode.auto.FixedSpotShot.Cell.fromNumber(fixedSpotCell.v());
            multi.addData("Fixed-spot preload", "%s   (L2: which CELL is UP now = %s)", measured == org.firstinspires.ftc.teamcode.auto.FixedSpotShot.Cell.NOT_SET
                    ? "ON but FIXED_SPOT_CELL not set: vision shot only"
                    : org.firstinspires.ftc.teamcode.auto.FixedSpotShot.armed(fixedConfig(), upInInit) ? "ARMED: turret held centred, shoots from the measured spot"
                    : "spot measured for " + measured + ": vision shot unless that CELL is up", upInInit);
        }
        int pc = (int) Math.round(preloadCount.v());
        multi.addData("Preload (KNOWN)", org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY ? "%d %s   (R1 changes the count)" : "%d %s   (R1 count, R2 type)", pc, org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY || Math.round(preloadType.v()) == 0 ? "POLLEN" : "NECTAR");
        multi.addData("Ball path", mech.describeArchitecture(feeder != null));
        multi.addLine("Robot square against the wall, turret on its centre mark. Load exactly the preload above, NOT touching the flywheel.");
        if (pitWheelTest.v()) multi.addLine(">> PIT WHEEL TEST ON (robot on blocks!): hold L1 + Square/Triangle/Cross/Circle. Turn it off before a match.");
        dash.pushIfDirty();
        multi.update();
    }

    private final boolean[] held = new boolean[12];
    private boolean press(int i, boolean now) { boolean p = now && !held[i]; held[i] = now; return p; }

    @Override
    public void start() {
        bMustRelease = gamepad1.b;
        stopAll();
        SimpleAutoPlan.Config cfg = planConfig();
        runParams = runnerParams();
        List<String> problems = SimpleAutoPlan.validate(cfg);
        if (!problems.isEmpty()) {
            configError = problems.get(0);
            return;
        }
        try {
            runPlan = SimpleAutoPlan.build(cfg);
            runner = new SimpleAutoRunner(runPlan, runParams);
        } catch (RuntimeException e) {
            configError = e.getMessage();
            return;
        }
        detector = new FlywheelReadyDetector(detectorConfig());
        inventory.setKnown((int) Math.round(preloadCount.v()), "auto preload");
        startSec = getRuntime();
        hold = null;
        turret.start();
        if (follower != null) {
            follower.setPose(Pose.zero());
            follower.update();
            odometry.autoStartedAtZero();
        } else {
            odometry.update(getRuntime());
            odometry.autoStarted();
        }
        holdOnPinpoint = follower == null && Double.isFinite(odometry.headingDeg());
        firstShootIndex = -1;
        for (int i = 0; i < runPlan.size() && firstShootIndex < 0; i++) if (runPlan.get(i).kind == SimpleAutoPlan.Kind.SHOOT) firstShootIndex = i;
        startAlong = odometry.alongIn();
        startRight = odometry.rightIn();
        targetForward = 0; targetRight = 0;
        for (SimpleAutoPlan.Step st : runPlan) if (st.kind == SimpleAutoPlan.Kind.DRIVE) { targetForward += st.y * st.inches; targetRight += st.x * st.inches; }
        settleSec = 0; settleGood = 0; settleDone = false;
        if (follower != null) {
            hold = null;   // Pedro holds the heading
        } else if (holdOnPinpoint) {
            HeadingHold.Config hc = new HeadingHold.Config();
            hc.kP = headingKp.v();
            hc.maxCorrection = headingMax.v();
            hc.faultDeg = headingFaultDeg.v();
            try { hold = new HeadingHold(hc); hold.setTarget(0); } catch (RuntimeException bad) { hold = null; }
        } else if (headingHold.v()) {
            if (imu == null || imuStatus.startsWith("ERROR") || imuStatus.startsWith("no device")) {
                imuStatus = "HEADING HOLD REQUESTED BUT IMU UNUSABLE: driving without it";
            } else {
                try {
                    HeadingHold.Config hc = new HeadingHold.Config();
                    hc.kP = headingKp.v();
                    hc.maxCorrection = headingMax.v();
                    hc.faultDeg = headingFaultDeg.v();
                    hc.reversed = headingReverse.v();
                    hold = new HeadingHold(hc);
                    imu.resetYaw();
                    hold.setTarget(0);
                } catch (RuntimeException e) {
                    hold = null;
                    imuStatus = "HEADING HOLD DISABLED: " + e.getMessage();
                }
            }
        }
        enableServos();   // sends hood/compression positions, then powers the servos (no jump to end of travel)
        if (follower == null) applyDriveDirections();
        applyMechanismDirections();
        loopTimer.reset();
    }

    @Override
    public void loop() {
        double dt = Math.max(0.0, Math.min(0.1, loopTimer.seconds()));
        loopTimer.reset();
        lastDt = dt;
        handleSave();

        if (!gamepad1.b) bMustRelease = false;
        if (gamepad1.b && !bMustRelease) estop = true;
        if (configError != null || runner == null || estop || finished) {
            stopAll();
            if (turret != null && finished && !estop) centreTurret(dt);
            else if (turret != null && !turret.stopped()) turret.emergencyStop();
            if (!estop && finished) handleCalibration();
            showRunTelemetry();
            return;
        }

        odometry.update(getRuntime());
        double nowSec = getRuntime();
        TurretSystem.Request tr = new TurretSystem.Request();
        tr.nowSec = nowSec; tr.dt = Math.max(0.001, dt);
        tr.alliance = blue.v() ? AllianceColor.BLUE : AllianceColor.RED;
        tr.mode = TurretSystem.Mode.AUTO;
        tr.robotX = odometry.x(); tr.robotY = odometry.y(); tr.headingDeg = odometry.poseHeadingDeg(); tr.localized = odometry.usable();
        tr.yawRateDegPerSec = odometry.yawRateDeg(); tr.vForwardInPerSec = odometry.speedForward(); tr.vLeftInPerSec = odometry.speedLeft();
        tr.assistAllowed = follower == null && runner.shooting();   // only while stopped at the shot spot
        tr.aimToleranceIn = match.aimToleranceIn;
        // W03: armed fixed-spot preload holds the turret on its centre (no chassis assist) until the preload step is over.
        org.firstinspires.ftc.teamcode.auto.FixedSpotShot.Config fixedCfg = fixedConfig();
        boolean preloadPhase = firstShootIndex >= 0 && runner.stepIndex() <= firstShootIndex;
        boolean fixedArmed = org.firstinspires.ftc.teamcode.auto.FixedSpotShot.armed(fixedCfg, upInInit) && preloadPhase;
        if (fixedArmed) { tr.mode = TurretSystem.Mode.HOLD_CENTER; tr.assistAllowed = false; }
        aim = turret.update(tr);
        if (Double.isFinite(aim.target.tagRangeIn)) tagRange = aim.target.tagRangeIn;
        boolean external = true;   // R12: the shared ScoringSequencer fires in EVERY flywheel mode (no timed bypass)
        BallType preType = org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY || Math.round(preloadType.v()) == 0 ? BallType.POLLEN : BallType.NECTAR;
        BallType shotType = seqOut.ball != null ? seqOut.ball : preType;
        comp.select(shotType, seqOut.compressionShoot ? CompressionController.Step.SHOOT : CompressionController.Step.LOAD, nowSec);
        org.firstinspires.ftc.teamcode.scoring.JointShotOptimizer.Request oq = new org.firstinspires.ftc.teamcode.scoring.JointShotOptimizer.Request();
        oq.type = shotType; oq.rangeIn = tagRange; oq.currentRpm = lastRpm; oq.currentHood = hoodPos.v();
        autoPlan = optimizer.plan(oq);
        double[] shot = Double.isFinite(autoPlan.rpm) && Double.isFinite(autoPlan.hood) && autoPlan.source != org.firstinspires.ftc.teamcode.scoring.JointShotOptimizer.Source.BENCH_FALLBACK
                ? new double[]{autoPlan.rpm, autoPlan.hood} : null;
        if (!seqOut.freezeShotSettings) {
            if (shot != null && Math.abs(shot[0] - shotRpm.v()) > 5) shotRpm.local(shot[0]);
            if (shot != null && Math.abs(shot[1] - hoodPos.v()) > 0.002) hoodPos.local(shot[1]);
        }

        double rpm = readRpm();
        detector.update(dt, rpm, lastCommand.flywheelOn);
        // Velocity mode: the target can change with the distance, so compare with it directly.
        boolean atSpeed = openLoop.v() ? detector.ready() : Math.abs(Math.abs(rpm) - shotRpm.v()) <= 0.04 * shotRpm.v();
        if (follower != null) {
            boolean done = following != null && getRuntime() - followStart > 0.2 && (follower.holding() || !follower.isBusy());
            runner.followed(done);
        }
        runner.measured(odometry.usable() ? odometry.alongIn() : Double.NaN, odometry.usable() ? odometry.rightIn() : Double.NaN);
        // Interlocks: never shoot at an invalid target, uncalibrated compression, or with anything still moving.
        boolean compOk = comp.calibrated() && comp.ready(nowSec);
        // With a shot map, only in-envelope distances may shoot (no extrapolation); without one the tuned values stay.
        boolean aimed = aim.aimOk && (shotTable.size(shotType) == 0 || autoPlan.allowed);
        String aimWhy = !aim.aimOk ? aim.aimWhy : autoPlan.why;
        {
            org.firstinspires.ftc.teamcode.auto.FixedSpotShot.Input fi = new org.firstinspires.ftc.teamcode.auto.FixedSpotShot.Input();
            fi.upInInit = upInInit;
            fi.preloadStep = runner.shooting() && runner.stepIndex() == firstShootIndex;
            fi.odometryUsable = odometry.usable();
            fi.alongIn = odometry.alongIn() - startAlong; fi.rightIn = odometry.rightIn() - startRight;
            if (designed()) {
                fi.spotAlongIn = org.firstinspires.ftc.teamcode.auto.DesignedPreloadPath.SHOT_FORWARD_IN;
                fi.spotRightIn = -org.firstinspires.ftc.teamcode.auto.DesignedPreloadPath.SHOT_LEFT_IN * org.firstinspires.ftc.teamcode.auto.DesignedPreloadPath.sideways(blue.v());
            } else { fi.spotAlongIn = shotMoveFwd.v(); fi.spotRightIn = shotMoveStrafe.v() * (blue.v() ? -1 : 1); }
            fi.headingDeg = odometry.headingDeg();
            fi.turretDeg = aim.turretDeg;
            fi.turretHeldStraight = !turret.setup().continuous() && aim.measurement != null && !aim.measurement.usable() && Double.isFinite(aim.turretDeg) && aim.turretDeg == 0;
            fi.cameraFresh = aim.target.source == org.firstinspires.ftc.teamcode.vision.hive.HiveTargeting.Source.CAMERA && aim.target.ageSec <= 0.3;
            fi.cameraState = aim.target.state;
            fi.cameraErrorDeg = aim.errorDeg;
            fi.cameraToleranceDeg = aim.toleranceDeg;
            fixedVerdict = org.firstinspires.ftc.teamcode.auto.FixedSpotShot.decide(fixedCfg, fi);
            if (fixedVerdict.useFixed) { aimed = fixedVerdict.allowed; aimWhy = fixedVerdict.why; }
        }
        {
            boolean taught = color != null && color.taught(), atStage = false;
            BallType seen = null;
            if (taught) { try { color.read(); atStage = color.present(); seen = color.classify(); } catch (RuntimeException e) { taught = false; } }
            if (atStage) inventory.stageSeesBall();
            ScoringSequencer.Input in = new ScoringSequencer.Input();
            in.nowSec = nowSec;
            in.flywheelEnabled = lastCommand.flywheelOn;
            in.autoShoot = lastCommand.shootRequest;
            in.collect = lastCommand.intake;
            if (lastCommand.intake) intakeRan = true;   // auto does not count balls coming in
            in.batteryVolts = battery == null ? Double.NaN : battery.getVoltage();
            if (openLoop.v()) {
                // Power mode: readiness from the characterized detector; TIMED (no encoder) only if characterized.
                boolean timed = !useEncoder.v();
                in.externalSpeedReady = timed && !timedCharacterized.v() ? Boolean.FALSE : detector.ready();
                in.rpm = useEncoder.v() ? rpm : Double.NaN; in.targetRpm = 1;
            } else { in.rpm = rpm; in.targetRpm = shotRpm.v(); }
            in.stageSensor = taught; in.ballAtStage = atStage; in.sensedType = seen;
            in.fallbackType = preType; in.fallbackExplicit = true;   // the team chose the preload type in INIT
            in.knownBalls = inventory.knownCount();
            in.compCalibrated = comp.calibrated(); in.compReady = comp.ready(nowSec); in.compSetFor = comp.setFor();
            in.hoodCalibrated = servosEnabled && hood != null;
            in.hoodReady = servosEnabled && hood != null && hoodSettle.ready(nowSec);
            in.aimOk = aimed; in.aimWhy = aimWhy;
            in.architecture = mech.architecture; in.feederPresent = feeder != null;
            in.jamFault = transferJam.state() == org.firstinspires.ftc.teamcode.robot.JamMonitor.State.FAULT
                    || feederJam.state() == org.firstinspires.ftc.teamcode.robot.JamMonitor.State.FAULT;
            seqOut = seq.update(in);
            if (seqOut.shotReleased) inventory.released();
            runner.released(seqOut.shotReleased ? 1 : 0, seqOut.state == ScoringSequencer.State.FAULT);
            shotGate = seqOut.status + (openLoop.v() && !useEncoder.v() && !timedCharacterized.v() ? " | TIMED readiness not characterized: shots skipped" : "");
            stagedNow = atStage;
        }
        runner.wallClock(getRuntime() - startSec);
        SimpleAutoRunner.Command cmd = runner.update(dt, atSpeed && compOk && aimed);
        lastCommand = cmd;

        if (cmd.done && settleToTarget(dt)) return;
        if (cmd.done) {
            finished = true;
            finishedAt = runner.elapsed();
            stopAll();
            showRunTelemetry();
            return;
        }

        applyServoPositions(nowSec);
        lastHoldYaw = 0;
        if (hold != null && (cmd.x != 0 || cmd.y != 0)) {
            lastHoldYaw = hold.correction(holdOnPinpoint ? odometry.headingDeg() : readHeading());
        }
        boolean chassisAim = follower == null && runner.shooting() && cmd.x == 0 && cmd.y == 0 && cmd.yaw == 0 && aim.chassisDegPerSec != 0;
        if (follower != null) followLeg(cmd.leg);
        else if (chassisAim) aimChassis(aim.chassisDegPerSec);
        else if (cmd.x == 0 && cmd.y == 0 && cmd.yaw == 0 && holdOnPinpoint && hold != null && !hold.faulted()) straighten();
        else applyDrive(cmd, lastHoldYaw);
        applyFlywheel(external ? cmd.flywheelOn && seqOut.flywheelOn : cmd.flywheelOn);
        applySequencer(cmd, dt);

        boolean fed = external ? seqOut.shotReleased : cmd.feed && !lastFeed;
        if (fed) {
            shotLog.add(String.format(Locale.US, "#%d t=%.1fs %.0f rpm%s", shotLog.size() + 1, runner.elapsed(), rpm, external ? " (" + seqOut.releaseEvidence + ")" : ""));
        }
        lastFeed = cmd.feed;
        showRunTelemetry();
    }

    @Override
    public void stop() {
        stopAll();
        // For the TeleOp ball counter (Setup 7b): hand over the count only if auto knows it exactly.
        org.firstinspires.ftc.teamcode.match.BallCountHandoff.set(intakeRan ? -1 : inventory.knownCount());
        if (turret != null) turret.stop();
        dash.unregister();
    }

    // ================================================================ configuration
    private org.firstinspires.ftc.teamcode.auto.FixedSpotShot.Config fixedConfig() {
        org.firstinspires.ftc.teamcode.auto.FixedSpotShot.Config c = new org.firstinspires.ftc.teamcode.auto.FixedSpotShot.Config();
        c.enabled = fixedSpot.v();
        c.measuredFor = org.firstinspires.ftc.teamcode.auto.FixedSpotShot.Cell.fromNumber(fixedSpotCell.v());
        c.positionToleranceIn = Math.max(0.5, Math.min(6, fixedSpotPosTol.v()));
        c.headingToleranceDeg = Math.max(0.5, Math.min(5, fixedSpotHeadingTol.v()));
        return c;
    }

    private SimpleAutoPlan.Config planConfig() {
        SimpleAutoPlan.Config c = new SimpleAutoPlan.Config();
        c.route = (int) Math.round(route.v());
        c.blue = blue.v();
        c.startDelaySec = startDelay.v();
        c.shots = (int) Math.round(shots.v());
        c.inPerSecForward = ipsForward.v();
        c.inPerSecStrafe = ipsStrafe.v();
        c.shotMoveForwardIn = shotMoveFwd.v();
        c.shotMoveStrafeIn = shotMoveStrafe.v();
        c.pickupForwardIn = pickupFwd.v();
        c.pickupStrafeIn = pickupStrafe.v();
        c.pickupSettleSec = pickupSettle.v();
        c.parkForwardIn = parkFwd.v();
        c.parkStrafeIn = parkStrafe.v();
        return c;
    }

    private SimpleAutoRunner.Params runnerParams() {
        SimpleAutoRunner.Params p = new SimpleAutoRunner.Params();
        p.slewPerSec = slew.v() > 0 ? slew.v() : p.slewPerSec;
        p.spinupMaxSec = spinupMax.v();
        p.feedPulseSec = feedPulse.v();
        p.minRecoverSec = minRecover.v();
        p.recoverMaxSec = recoverMax.v();
        p.parkByElapsedSec = parkBy.v();
        p.noNewShotAfterSec = noNewShotAfter.v();
        p.externalShooter = true;   // R12: the shared ScoringSequencer fires in every flywheel mode
        return p;
    }

    private FlywheelReadyDetector.Config detectorConfig() {
        FlywheelReadyDetector.Config d = new FlywheelReadyDetector.Config();
        if (!openLoop.v()) {
            d.mode = FlywheelReadyDetector.Mode.VELOCITY;
            d.targetRpm = shotRpm.v();
        } else {
            d.mode = useEncoder.v() ? FlywheelReadyDetector.Mode.OPEN_LOOP : FlywheelReadyDetector.Mode.TIMED;
        }
        d.minOnSec = minSpinup.v();
        d.timedSpinupSec = timedSpinup.v();
        return d;
    }

    // ================================================================ saving
    private void loadSaved() {
        Map<String, String> saved = SimpleAutoStorage.load();
        int used = 0;
        for (Map.Entry<String, DashboardTunables.Num> e : persistNums.entrySet()) {
            String v = saved.get(e.getKey());
            if (v == null) continue;
            try {
                double d = Double.parseDouble(v);
                if (!Double.isNaN(d) && !Double.isInfinite(d)) { e.getValue().local(d); used++; }
            } catch (NumberFormatException ignored) { }
        }
        for (Map.Entry<String, DashboardTunables.Flag> e : persistFlags.entrySet()) {
            String v = saved.get(e.getKey());
            if (v == null) continue;
            e.getValue().local(Boolean.parseBoolean(v));
            used++;
        }
        storageStatus = saved.isEmpty() ? "" : "loaded " + used + " values from " + SimpleAutoStorage.FILE_NAME;
    }

    private void handleSave() {
        boolean options = gamepad1.options;
        if (options && !prevOptions) {
            Map<String, String> out = SimpleAutoStorage.load();
            for (Map.Entry<String, DashboardTunables.Num> e : persistNums.entrySet()) out.put(e.getKey(), Double.toString(e.getValue().v()));
            for (Map.Entry<String, DashboardTunables.Flag> e : persistFlags.entrySet()) out.put(e.getKey(), Boolean.toString(e.getValue().v()));
            saveStatus = SimpleAutoStorage.save(out) ? "SAVED " + out.size() + " values" : "SAVE FAILED (see logcat)";
        }
        prevOptions = options;
    }

    /**
     * After a run that only drove straight, the measured distance gives the real speed:
     * speed = distance / full-power seconds driven. Calibrate with route 0.
     */
    private void handleCalibration() {
        if (!applyMeasured.v()) return;
        applyMeasured.local(false);
        double fwdSec = runner.forwardEquivalentSeconds();
        double strSec = runner.strafeEquivalentSeconds();
        if (measuredFwd.v() > 0 && fwdSec > 0.2) ipsForward.local(round1(measuredFwd.v() / fwdSec));
        if (measuredStrafe.v() > 0 && strSec > 0.2) ipsStrafe.local(round1(measuredStrafe.v() / strSec));
        saveStatus = "Applied measured speeds. Press OPTIONS to save them.";
    }

    private static double round1(double v) { return Math.round(v * 10.0) / 10.0; }

    // ================================================================ hardware helpers
    private DcMotor motor(String name) {
        try {
            DcMotor m = hardwareMap.get(DcMotor.class, name);
            m.setPower(0);
            return m;
        } catch (Exception e) {
            hardwareProblems.add("motor \"" + name + "\" not found");
            return null;
        }
    }

    private Servo servo(String name) {
        try {
            Servo s = hardwareMap.get(Servo.class, name);
            if (s instanceof PwmControl) {
                ((PwmControl) s).setPwmRange(AXON_PWM_RANGE);
                ((PwmControl) s).setPwmDisable();
            }
            return s;
        } catch (Exception e) {
            hardwareProblems.add("servo \"" + name + "\" not found");
            return null;
        }
    }

    /**
     * Position first, then power. Powering a servo before it has a position makes it run to its
     * last/default position (the hood slammed to the end of travel, then dropped back).
     */
    private void enableServos() {
        if (!match.servosDone) return;   // never tuned: the saved numbers are guesses that could jam the hood
        servosEnabled = true;
        applyServoPositions();
        if (hood instanceof PwmControl) ((PwmControl) hood).setPwmEnable();
        if (compression instanceof PwmControl) ((PwmControl) compression).setPwmEnable();
    }

    private void applyServoPositions() { applyServoPositions(getRuntime()); }

    private void applyServoPositions(double nowSec) {
        if (!servosEnabled) return;
        if (hood != null) hood.setPosition(clamp01(hoodSettle.command(clamp01(hoodPos.v()), nowSec)));
        if (compression != null) compression.setPosition(clamp01(comp.calibrated() && Double.isFinite(comp.commanded()) ? comp.commanded() : compressionPos.v()));
    }

    private void applyDriveDirections() {
        boolean[] want = {revFL.v(), revBL.v(), revFR.v(), revBR.v()};
        for (int i = 0; i < 4; i++) {
            if (drive[i] == null) continue;
            if (!appliedReverseKnown[i] || appliedReverse[i] != want[i]) {
                drive[i].setDirection(want[i] ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
                appliedReverse[i] = want[i];
                appliedReverseKnown[i] = true;
            }
        }
    }

    /** Directions come from the Setup 7 profiles (MechanismProfiles.Profile#reversed); the motors stay FORWARD. */
    private void applyMechanismDirections() {
        if (intake != null) intake.setDirection(DcMotorSimple.Direction.FORWARD);
        if (transfer != null) transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        if (feeder != null) feeder.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    /** Pit-only: spin wheels forward one at a time so wrong directions are obvious before a floor run. */
    private void wheelTest() {
        double[] p = new double[4];
        final double power = 0.30;
        if (!pitWheelTest.v()) {
            // Match safety: nothing moves in INIT unless the pit-only switch is on in the Dashboard.
        } else if (gamepad1.left_bumper) {
            if (gamepad1.x) p[0] = power;
            if (gamepad1.y) p[2] = power;
            if (gamepad1.a) p[1] = power;
            if (gamepad1.b) p[3] = power;
        } else if (gamepad1.right_bumper) {
            double[] m = BasicDrive.powers(0, 1, 0, power);
            if (m != null) p = m;
        } else if (gamepad1.right_trigger > 0.5) {
            double[] m = BasicDrive.powers(1, 0, 0, power);
            if (m != null) p = m;
        }
        for (int i = 0; i < 4; i++) if (drive[i] != null) drive[i].setPower(p[i]);
    }

    /** (Re)initialises the IMU when the mounting numbers change. Only in INIT; never while driving. */
    private void applyImuOrientation() {
        if (imu == null) return;
        int logo = (int) Math.round(imuLogo.v());
        int usb = (int) Math.round(imuUsb.v());
        if (logo == imuLogoApplied && usb == imuUsbApplied) return;
        imuLogoApplied = logo;
        imuUsbApplied = usb;
        try {
            RevHubOrientationOnRobot.LogoFacingDirection[] logos = {
                    RevHubOrientationOnRobot.LogoFacingDirection.UP, RevHubOrientationOnRobot.LogoFacingDirection.DOWN,
                    RevHubOrientationOnRobot.LogoFacingDirection.FORWARD, RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                    RevHubOrientationOnRobot.LogoFacingDirection.LEFT, RevHubOrientationOnRobot.LogoFacingDirection.RIGHT};
            RevHubOrientationOnRobot.UsbFacingDirection[] usbs = {
                    RevHubOrientationOnRobot.UsbFacingDirection.UP, RevHubOrientationOnRobot.UsbFacingDirection.DOWN,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD, RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD,
                    RevHubOrientationOnRobot.UsbFacingDirection.LEFT, RevHubOrientationOnRobot.UsbFacingDirection.RIGHT};
            if (logo < 0 || logo > 5 || usb < 0 || usb > 5) throw new IllegalArgumentException("IMU facing values must be 0 to 5");
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(logos[logo], usbs[usb])));
            imuStatus = "ok (logo " + logo + ", usb " + usb + ")";
        } catch (RuntimeException e) {
            imuStatus = "ERROR: " + e.getMessage() + " (logo and USB must face different, perpendicular directions)";
        }
    }

    private double readHeading() {
        if (imu == null) return Double.NaN;
        try {
            lastHeadingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        } catch (RuntimeException e) {
            lastHeadingDeg = Double.NaN;
        }
        return lastHeadingDeg;
    }

    private double readRpm() {
        if (flywheel == null) return 0;
        try {
            double tpr = ticksPerRev.v() > 0 ? ticksPerRev.v() : 28.0;
            lastRpm = flywheel.getVelocity() * 60.0 / tpr;
        } catch (RuntimeException e) {
            lastRpm = 0;
        }
        return lastRpm;
    }

    private double startAlong, startRight, targetForward, targetRight, settleSec, settleGood;
    private boolean settleDone;
    private String settleStatus = "";

    /**
     * The legs are done: nudge the robot onto the exact planned spot (and heading) with the Pinpoint, so
     * sliding or drift does not matter. Returns true while it is still correcting.
     */
    private boolean settleToTarget(double dt) {
        if (settleDone || follower != null || !odometry.usable() || getRuntime() - startSec > 29.0) { settleDone = true; stopDrive(); return false; }
        double eF = targetForward - (odometry.alongIn() - startAlong);
        double eR = targetRight - (odometry.rightIn() - startRight);
        double eH = -odometry.headingDeg();
        eH -= 360 * Math.round(eH / 360);
        if (!Double.isFinite(eF + eR + eH)) { settleDone = true; return false; }
        settleSec += dt;
        boolean still = Math.abs(odometry.speedForward()) < 2 && Math.abs(odometry.speedLeft()) < 2 && Math.abs(odometry.yawRateDeg()) < 5;
        boolean close = Math.abs(eF) < 0.4 && Math.abs(eR) < 0.4 && Math.abs(eH) < 2 && still;   // position, heading AND velocity
        settleGood = close ? settleGood + dt : 0;
        settleStatus = String.format(Locale.US, "off by %.1f in forward, %.1f in right, %.1f deg", eF, eR, -eH);
        if (settleGood > 0.25 || settleSec > 3.0) { settleDone = true; stopDrive(); return false; }
        double y = push(eF), x = push(eR);
        double yaw = Math.abs(eH) < 1 ? 0 : Math.signum(eH) * Math.max(0.10, Math.min(0.25, 0.02 * Math.abs(eH)));
        double[] p = BasicDrive.powers(x, y, yaw, 1);
        for (int i = 0; i < 4; i++) if (drive[i] != null && p != null) drive[i].setPower(p[i]);
        multi.addData("FINAL CORRECTION", settleStatus);
        multi.update();
        return true;
    }

    /** Power for an error in inches: enough to move, gentle near the mark. */
    private static double push(double errIn) {
        if (Math.abs(errIn) < 0.3) return 0;
        return Math.signum(errIn) * Math.max(0.13, Math.min(0.30, 0.05 * Math.abs(errIn)));
    }

    /** Stopped between legs or at the end: turn in place back to the start heading if it twisted. */
    private void straighten() {
        double err = -odometry.headingDeg();
        err -= 360 * Math.round(err / 360);
        if (!Double.isFinite(err) || Math.abs(err) < 1.5 || Math.abs(err) > 30) { stopDrive(); return; }
        double yaw = Math.signum(err) * Math.max(0.12, Math.min(0.30, 0.02 * Math.abs(err)));   // + = turn left
        double[] p = BasicDrive.powers(0, 0, yaw, 1);
        for (int i = 0; i < 4; i++) if (drive[i] != null && p != null) drive[i].setPower(p[i]);
    }

    /**
     * Turret held straight (no measured angle): at the shot spot, turn the robot in place so the locked CELL is in
     * the middle of the picture. errorDeg + = target LEFT of the camera centre; never turns more than
     * {@link #CHASSIS_AIM_MAX_DEG} from the start heading (straighten() / the heading hold turn it back for the park).
     */
    private void aimChassis(double degPerSec) {
        double heading = odometry.headingDeg();
        if (Math.abs(degPerSec) < 4.0
                || (Double.isFinite(heading) && Math.abs(heading) > chassisAimMaxDeg() && Math.signum(degPerSec) == Math.signum(heading))) {
            stopDrive();
            return;
        }
        // The turret system asks for a turn rate (+ = left); conservative power until the turn rate is measured.
        double yaw = Math.signum(degPerSec) * Math.max(0.10, Math.min(0.25, Math.abs(degPerSec) / 360.0));
        double[] p = BasicDrive.powers(0, 0, yaw, 1);
        for (int i = 0; i < 4; i++) if (drive[i] != null && p != null) drive[i].setPower(p[i]);
    }

    /** Stays inside the heading-hold fault limit so the park legs can still turn back. */
    private double chassisAimMaxDeg() { return Math.max(0, Math.min(CHASSIS_AIM_MAX_DEG, headingFaultDeg.v() - 5)); }

    private static final double CHASSIS_AIM_MAX_DEG = 25;

    private void applyDrive(SimpleAutoRunner.Command cmd, double holdYaw) {
        double cap = Math.max(0.0, Math.min(1.0, drivePower.v()));
        double yaw = Math.max(-1.0, Math.min(1.0, cmd.yaw + holdYaw));
        double[] p = cap > 0 ? BasicDrive.powers(cmd.x, cmd.y, yaw, cap) : null;
        if (p == null) { stopDrive(); return; }
        for (int i = 0; i < 4; i++) if (drive[i] != null) drive[i].setPower(p[i]);
    }

    private void applyFlywheel(boolean on) {
        if (flywheel == null) return;
        if (!on) {
            if (flywheelWasOn) setFlywheelOff();
            flywheelWasOn = false;
            return;
        }
        flywheelWasOn = true;
        if (openLoop.v()) {
            if (flywheelMode != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                flywheelMode = DcMotor.RunMode.RUN_WITHOUT_ENCODER;
                lastFlywheelSetpoint = Double.NaN;
            }
            double power = clamp01(shotPower.v());
            if (power != lastFlywheelSetpoint) { flywheel.setPower(power); lastFlywheelSetpoint = power; }
        } else {
            if (flywheelMode != DcMotor.RunMode.RUN_USING_ENCODER) {
                flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                flywheelMode = DcMotor.RunMode.RUN_USING_ENCODER;
                lastFlywheelSetpoint = Double.NaN;
                lastPidfSig = Double.NaN;
            }
            double sig = kP.v() * 1e6 + kI.v() * 1e4 + kD.v() * 1e2 + kF.v();
            if (sig != lastPidfSig) {
                try {
                    flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(kP.v(), kI.v(), kD.v(), kF.v()));
                } catch (RuntimeException ignored) { }
                lastPidfSig = sig;
            }
            double tps = shotRpm.v() * (ticksPerRev.v() > 0 ? ticksPerRev.v() : 28.0) / 60.0;
            // Every loop: FlywheelPair runs the battery-compensated speed loop one step per call.
            flywheel.setVelocity(tps);
            lastFlywheelSetpoint = tps;
        }
    }

    private void setFlywheelOff() {
        if (flywheel == null) return;
        try {
            if (flywheelMode != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                flywheelMode = DcMotor.RunMode.RUN_WITHOUT_ENCODER;
            }
            flywheel.setPower(0);
        } catch (RuntimeException ignored) { }
        lastFlywheelSetpoint = Double.NaN;
    }

    /** Velocity mode: the sequencer decides intake, transfer and feeder (it never feeds when a check fails). */
    private boolean stagedNow;

    /** Setup 7 profiles (power, direction, slew) + jam monitors, exactly as BIOBUZZ Match. */
    private void applySequencer(SimpleAutoRunner.Command cmd, double dt) {
        boolean dedicated = mech.architecture == ScoringSequencer.Architecture.DEDICATED_FEEDER;
        boolean feeding = seqOut.state == ScoringSequencer.State.FEED_ONE_BALL;
        double tw = seqOut.transfer, fw = seqOut.feeder;
        if (tw > 0 || fw > 0) {
            tw = transferJam.update(tw, amps(transfer, mech.transfer.stallAmps), stagedNow, !dedicated && feeding, getRuntime());
            fw = feederJam.update(fw, amps(feeder, mech.feeder.stallAmps), stagedNow, dedicated && feeding, getRuntime());
        } else { transferJam.update(0, Double.NaN, false, false, getRuntime()); feederJam.update(0, Double.NaN, false, false, getRuntime()); }
        if (intake != null) intake.setPower(mech.intake.output(seqOut.intake, dt));
        if (transfer != null) transfer.setPower(mech.transfer.output(tw, dt));
        if (feeder != null) feeder.setPower(mech.feeder.output(fw, dt));
    }

    private static double amps(DcMotor m, double stallAmps) {
        if (!Double.isFinite(stallAmps) || !(m instanceof com.qualcomm.robotcore.hardware.DcMotorEx)) return Double.NaN;
        try { return ((com.qualcomm.robotcore.hardware.DcMotorEx) m).getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS); }
        catch (RuntimeException e) { return Double.NaN; }
    }

    private static org.firstinspires.ftc.teamcode.robot.JamMonitor.Config jam(double amps) {
        org.firstinspires.ftc.teamcode.robot.JamMonitor.Config c = new org.firstinspires.ftc.teamcode.robot.JamMonitor.Config();
        c.stallAmps = amps;
        return c;
    }

    private void centreTurret(double dt) {
        TurretSystem.Request r = new TurretSystem.Request();
        r.nowSec = getRuntime(); r.dt = Math.max(0.001, dt); r.mode = TurretSystem.Mode.HOLD_CENTER;
        aim = turret.update(r);
    }

    private DcMotor optionalMotor(String name) {
        try {
            DcMotor m = hardwareMap.get(DcMotor.class, name);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setPower(0);
            return m;
        } catch (RuntimeException none) { return null; }
    }


    /** Starts a Pedro line for each new leg; between legs Pedro holds the robot where the last one ended. */
    private void followLeg(SimpleAutoPlan.Step leg) {
        if (leg != null && leg != following) {
            // R12: the leg's ABSOLUTE planned end (accumulated from the start, skipped legs included), so errors do not
            // carry over and a time-out jump to park goes to the planned park spot from wherever the robot is.
            double[] end = runner.plannedEnd();
            targetX = end[0];   // Pedro: x forward, y left
            targetY = -end[1];
            Pose from = follower.pose();
            follower.follow(Paths.line(new Pose(from.x(), from.y(), 0), new Pose(targetX, targetY, 0)).constant(0));
            followStart = getRuntime();
        }
        following = leg;
        follower.update();
    }

    private void stopDrive() {
        if (follower != null) { try { follower.stop(); follower.update(); } catch (RuntimeException ignored) { } }
        for (DcMotor m : drive) if (m != null) { try { m.setPower(0); } catch (RuntimeException ignored) { } }
    }

    private void stopAll() {
        stopDrive();
        setFlywheelOff();
        flywheelWasOn = false;
        for (DcMotor m : new DcMotor[]{intake, transfer}) {
            if (m != null) { try { m.setPower(0); } catch (RuntimeException ignored) { } }
        }
        if (feeder != null) { try { feeder.setPower(0); } catch (RuntimeException ignored) { } }
    }

    private static double clamp01(double v) { return Double.isNaN(v) ? 0 : Math.max(0, Math.min(1, v)); }
    private static double clamp(double v) { return Double.isNaN(v) ? 0 : Math.max(-1, Math.min(1, v)); }

    // ================================================================ telemetry
    private void showRunTelemetry() {
        if (!settleStatus.isEmpty()) multi.addData("Final spot", settleStatus);
        if (!shotGate.isEmpty()) multi.addData("Shot gate", shotGate);
        if (fixedVerdict.useFixed) multi.addData("Fixed-spot preload", fixedVerdict.allowed ? "aim OK (turret centred at the measured spot)" : fixedVerdict.why);
        multi.addData("Target", aim.target.describe());
        multi.addData("Turret", aim.status);
        multi.addLine("=== BIOBUZZ SIMPLE AUTO ===");
        if (configError != null) {
            multi.addData("NOT RUNNING", configError);
            multi.addData("Dashboard", dashStatus + " | " + dash.editSummary());
            dash.pushIfDirty();
            multi.update();
            return;
        }
        if (estop) multi.addData("STATE", "E-STOPPED (Circle). Everything is off.");
        else if (finished) multi.addData("STATE", "FINISHED at " + String.format(Locale.US, "%.1f s", finishedAt));
        else multi.addData("STATE", "RUNNING");
        if (runner != null) {
            multi.addData("Time", "%.1f / 30 s", runner.elapsed());
            multi.addData("Step", lastCommand.label + " - " + lastCommand.status);
            if (!lastCommand.event.isEmpty()) multi.addData("EVENT", lastCommand.event);
            multi.addData("Shots fed", "%d (%s)", runner.shotsFired(), shotLog.isEmpty() ? "none yet" : shotLog.get(shotLog.size() - 1));
            multi.addData("Drive cmd (x, y)", "%.2f, %.2f x %.2f power", lastCommand.x, lastCommand.y, drivePower.v());
        }
        if (hold != null) {
            multi.addData("Heading hold", hold.faulted() ? "FAULTED, driving without it: " + hold.faultReason()
                    : String.format(Locale.US, "ON  error %.1f deg, correction %.2f", hold.lastErrorDeg(), lastHoldYaw));
        } else if (headingHold.v()) {
            multi.addData("Heading hold", imuStatus);
        }
        multi.addData("Flywheel rpm", "%.0f (%s)", lastRpm, lastCommand.flywheelOn ? "ON" : "off");
        if (detector != null) {
            multi.addData("Ready", detector.ready() + (detector.noSignal() ? "  *** NO ENCODER SIGNAL: using timer ***" : "")
                    + (Double.isNaN(detector.baselineRpm()) ? "" : String.format(Locale.US, "  baseline %.0f rpm", detector.baselineRpm())));
        }
        if (battery != null) multi.addData("Battery", "%.2f V", battery.getVoltage());
        for (int i = 0; i < shotLog.size(); i++) multi.addData("Shot " + (i + 1), shotLog.get(i));
        if (finished && runner != null) {
            multi.addData("Calibration", String.format(Locale.US,
                    "full-power seconds driven: forward %.2f, strafe %.2f. Measure distance, type MEASURED_*_IN, tick APPLY_MEASURED_SPEEDS, press OPTIONS.",
                    runner.forwardEquivalentSeconds(), runner.strafeEquivalentSeconds()));
            if (!saveStatus.isEmpty()) multi.addData("Last save", saveStatus);
        }
        multi.addData("Loop", "%.0f ms", lastDt * 1000.0);
        multi.addData("Dashboard", dashStatus + " | " + dash.editSummary());
        dash.pushIfDirty();
        multi.update();
    }

    private static String routeName(int r) {
        return r >= 0 && r < ROUTE_NAMES.length ? ROUTE_NAMES[r] : "INVALID (" + r + ")";
    }

    private static String stepIcon(SimpleAutoPlan.Step s) {
        switch (s.kind) {
            case WAIT: return "WAIT";
            case DRIVE: return "DRIVE";
            default: return "SHOOT";
        }
    }

    private static String describe(SimpleAutoPlan.Step s) {
        switch (s.kind) {
            case SHOOT:
                return s.label + ": " + s.shots + " balls";
            case DRIVE:
                String dir = s.y > 0 ? "forward" : s.y < 0 ? "back" : s.x > 0 ? "strafe right" : "strafe left";
                return String.format(Locale.US, "%s: %s %.2f s%s", s.label, dir, s.seconds, s.intake ? " (intake on)" : "");
            default:
                return String.format(Locale.US, "%s: %.1f s%s", s.label, s.seconds, s.intake ? " (intake on)" : "");
        }
    }
}
