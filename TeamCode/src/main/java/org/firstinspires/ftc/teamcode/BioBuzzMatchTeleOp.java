package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.auto.HeadingHold;
import org.firstinspires.ftc.teamcode.match.AllianceColor;
import org.firstinspires.ftc.teamcode.match.MatchSetup;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.robot.BasicDrive;
import org.firstinspires.ftc.teamcode.robot.FlywheelPair;
import org.firstinspires.ftc.teamcode.scoring.LauncherSetup;
import org.firstinspires.ftc.teamcode.scoring.ShooterCalibrationStorage;
import org.firstinspires.ftc.teamcode.scoring.ShotMapSearch;
import org.firstinspires.ftc.teamcode.setup.BallColorSensor;
import org.firstinspires.ftc.teamcode.setup.BringUpStorage;
import org.firstinspires.ftc.teamcode.setup.DriveDirections;
import org.firstinspires.ftc.teamcode.turret.TurretHardwareConfig;
import org.firstinspires.ftc.teamcode.turret.TurretTravel;
import org.firstinspires.ftc.teamcode.turret.VisionAimController;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Match TeleOp for the robot as built: no Pedro tuning, no turret encoder, no feeder. A missing device is
 * listed on the Driver Station and the rest keeps working.
 *
 * <p><b>Put the turret on its centre mark before INIT.</b> INIT: X = blue, B = red.
 *
 * <p>Driver 1: sticks drive. R2 intake, L2 eject, L1 slow. Y field-centric on/off, X "this way is forward",
 * A heading hold on/off.
 * <br>Driver 2: A flywheel on/off, RB hold = FIRE (only feeds at speed), LB hold = run transfer by hand,
 * Y pollen/nectar, D-pad left/right shot distance, up/down hood trim, left stick turret, L2 hold = auto-aim,
 * B = stop shooter. BACK + A = turret is on its mark, BACK + X = flip turret direction, BACK + Y = flip aim
 * direction (both saved).
 */
@TeleOp(name = "BIOBUZZ Match", group = "Competition")
public final class BioBuzzMatchTeleOp extends OpMode {
    /** Stop this far from the mark. The turret physically reaches 130 deg; the margin covers estimate error. */
    private static final double TURRET_LIMIT_DEG = 105;
    /** Positional pinion servo only: turret degrees for the servo's full 0..1 travel (measured: 260). */
    private static final double TURRET_SPAN_DEG = 260;
    /** Continuous pinion servo only: turret speed at full power. Estimate; too high only stops early. */
    private static final double TURRET_FULL_DEG_PER_SEC = 210;
    private static final double TURRET_STICK_DEG_PER_SEC = 60;
    private static final boolean CAMERA_UPSIDE_DOWN = true;
    private static final double READY_FRACTION = 0.04;
    private static final String SAVE_FILE = "biobuzz_match.txt";
    private static final PwmControl.PwmRange AXON = new PwmControl.PwmRange(500, 2500, 20000);

    private final DcMotor[] drive = new DcMotor[4];
    private DcMotor intake, transfer;
    private FlywheelPair flywheel;
    private Servo hood, compression, turretServo;
    private CRServo turretCr;
    private BallColorSensor color;
    private Limelight3A limelight;
    private GoBildaPinpointDriver pinpoint;
    private final List<String> missing = new ArrayList<String>();

    private ShooterCalibrationStorage.Data bench;
    private LauncherSetup launcher;
    private List<ShotMapSearch.Point> pollenShots, nectarShots;
    private final TurretTravel travel = new TurretTravel(TURRET_LIMIT_DEG);
    private final VisionAimController aim = new VisionAimController();
    private int turretSign = 1, aimSign = 1;

    private BallType ball = BallType.POLLEN;
    private int shotIndex;
    private boolean flywheelOn, fieldCentric, headingHoldOn;
    private double hoodTrim, headingZero, lastTurnSec, lastSec;
    private HeadingHold hold;
    private String note = "";
    private final boolean[] was = new boolean[16];

    @Override public void init() {
        bench = ShooterCalibrationStorage.load();
        launcher = BringUpStorage.launcher();
        pollenShots = sorted(BallType.POLLEN);
        nectarShots = sorted(BallType.NECTAR);
        loadSigns();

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
        // The pinion may be configured as a normal or a continuous servo; use whichever it is.
        try { turretCr = hardwareMap.get(CRServo.class, TurretHardwareConfig.SERVO_NAME); turretCr.setPower(0); }
        catch (RuntimeException notContinuous) { turretCr = null; turretServo = servo(TurretHardwareConfig.SERVO_NAME); }
        if (turretCr instanceof PwmControl) ((PwmControl) turretCr).setPwmRange(AXON);
        try { color = new BallColorSensor(BringUpStorage.colors()); color.initialize(hardwareMap); }
        catch (RuntimeException e) { color = null; missing.add(BallColorSensor.NAME); }
        try { limelight = hardwareMap.get(Limelight3A.class, "limelight"); limelight.pipelineSwitch(0); limelight.start(); }
        catch (RuntimeException e) { limelight = null; missing.add("limelight"); }
        try { pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PedroConstants.PINPOINT_NAME); pinpoint.resetPosAndIMU(); }
        catch (RuntimeException e) { pinpoint = null; missing.add(PedroConstants.PINPOINT_NAME); }

        VisionAimController.Config c = new VisionAimController.Config();
        c.maxPower = 0.25;
        aim.setConfig(c);
    }

    @Override public void init_loop() {
        MatchSetup.pickFromGamepad(gamepad1.x, gamepad1.b);
        telemetry.addLine("TURRET ON ITS CENTRE MARK?  Nothing moves until START.");
        telemetry.addData("Alliance (X blue / B red)", MatchSetup.alliance());
        telemetry.addData("Missing", missing.isEmpty() ? "nothing" : missing.toString());
    }

    @Override public void start() {
        travel.zero();
        applyServos();
        // Position first, then power, so nothing runs to the end of its travel.
        if (turretServo != null) turretServo.setPosition(0.5);
        for (Servo s : new Servo[]{hood, compression, turretServo}) if (s instanceof PwmControl) ((PwmControl) s).setPwmEnable();
        lastSec = getRuntime();
    }

    @Override public void loop() {
        double now = getRuntime(), dt = Math.max(0.001, now - lastSec);
        lastSec = now;
        driveLoop(now);
        shooterLoop();
        turretLoop(dt);
        telemetry.addData("Alliance", MatchSetup.alliance() == AllianceColor.UNKNOWN ? "NOT PICKED: auto-aim off" : MatchSetup.alliance());
        if (!missing.isEmpty()) telemetry.addData("MISSING", missing);
        if (!note.isEmpty()) telemetry.addLine(note);
    }

    @Override public void stop() {
        for (DcMotor m : drive) set(m, 0);
        set(intake, 0);
        set(transfer, 0);
        if (flywheel != null) flywheel.setPower(0);
        if (turretCr != null) turretCr.setPower(0);
        if (limelight != null) limelight.stop();
    }

    // ---------------------------------------------------------------- driver 1
    private void driveLoop(double now) {
        double x = stick(gamepad1.left_stick_x), y = stick(-gamepad1.left_stick_y), yaw = stick(-gamepad1.right_stick_x);
        double heading = Double.NaN;
        if (pinpoint != null) {
            try { pinpoint.update(); heading = pinpoint.getHeading(AngleUnit.DEGREES); } catch (RuntimeException ignored) { }
        }
        if (edge(0, gamepad1.x) && Double.isFinite(heading)) headingZero = heading;
        if (edge(1, gamepad1.y)) fieldCentric = !fieldCentric;
        if (edge(2, gamepad1.a)) { headingHoldOn = !headingHoldOn; hold = null; }

        if (fieldCentric && Double.isFinite(heading)) {
            double h = Math.toRadians(heading - headingZero), right = x * Math.cos(h) + y * Math.sin(h);
            y = y * Math.cos(h) - x * Math.sin(h);
            x = right;
        }
        if (yaw != 0) { lastTurnSec = now; hold = null; }
        else if (headingHoldOn && now - lastTurnSec > 0.3 && Double.isFinite(heading)) {
            if (hold == null) { hold = new HeadingHold(new HeadingHold.Config()); hold.setTarget(heading); }
            if (x != 0 || y != 0) yaw = hold.correction(heading);
            else hold.setTarget(heading);
            if (hold.faulted()) { headingHoldOn = false; note = "Heading hold off: " + hold.faultReason(); hold = null; }
        }
        double[] p = BasicDrive.powers(clip(x), clip(y), clip(yaw), 1);
        // powers() normalises to the cap only when a wheel saturates, so light sticks stay gentle.
        double scale = gamepad1.left_bumper ? 0.4 : 1.0;
        for (int i = 0; i < 4; i++) set(drive[i], p == null ? 0 : p[i] * scale);
        telemetry.addData("Drive", "%s | heading hold %s", fieldCentric ? "FIELD-CENTRIC" : "robot-centric", headingHoldOn ? "ON" : "off");
    }

    // ---------------------------------------------------------------- shooter, intake, transfer
    private void shooterLoop() {
        boolean combo = gamepad2.back;
        if (edge(3, gamepad2.a) && !combo) flywheelOn = !flywheelOn;
        if (edge(4, gamepad2.y) && !combo) { ball = ball == BallType.POLLEN ? BallType.NECTAR : BallType.POLLEN; shotIndex = 0; }
        if (edge(5, gamepad2.dpad_right)) shotIndex++;
        if (edge(6, gamepad2.dpad_left)) shotIndex--;
        if (edge(7, gamepad2.dpad_up)) hoodTrim += 0.01;
        if (edge(8, gamepad2.dpad_down)) hoodTrim -= 0.01;
        if (gamepad2.b) flywheelOn = false;
        shotIndex = Math.max(0, Math.min(Math.max(0, shots().size() - 1), shotIndex));

        double target = targetRpm(), rpm = 0;
        if (flywheel != null) {
            double tpr = bench.ticksPerRev > 0 ? bench.ticksPerRev : 28;
            rpm = Math.abs(flywheel.getVelocity()) * 60 / tpr;
            if (flywheelOn) flywheel.setVelocity(target * tpr / 60); else flywheel.setPower(0);
        }
        boolean ready = flywheelOn && Math.abs(rpm - target) <= READY_FRACTION * target;
        boolean feeding = gamepad2.right_bumper && ready && !gamepad2.b;

        boolean ballAtSensor = false;
        if (color != null && color.taught()) {
            try {
                color.read();
                ballAtSensor = color.present();
                BallType seen = color.classify();
                if (seen != null && seen != ball && !feeding) { ball = seen; shotIndex = Math.min(shotIndex, Math.max(0, shots().size() - 1)); }
            } catch (RuntimeException ignored) { }
        }
        // There is no feeder: the transfer pushes balls into the flywheel. While collecting, it runs only until
        // a ball reaches the colour sensor (and not at all if the sensor is not taught).
        boolean collecting = gamepad1.right_trigger > 0.3, eject = gamepad1.left_trigger > 0.3;
        boolean canLift = color != null && color.taught() && !ballAtSensor;
        set(intake, eject ? -1 : collecting || feeding ? 1 : 0);
        set(transfer, eject ? -1 : feeding || gamepad2.left_bumper || (collecting && canLift) ? 1 : 0);
        applyServos();

        telemetry.addData("Ball", "%s%s", ball, color == null || !color.taught() ? "  (sensor not taught: Y switches)" : ballAtSensor ? "  (loaded)" : "");
        telemetry.addData("Flywheel", "%s  %.0f / %.0f rpm%s", flywheelOn ? "ON" : "off", rpm, target, ready ? "  READY" : "");
        telemetry.addData("Shot", shots().isEmpty() ? "bench setting (no shot map yet)"
                : String.format(Locale.US, "%.0f in  (%d of %d, D-pad left/right)", shots().get(shotIndex).rangeInches, shotIndex + 1, shots().size()));
        telemetry.addData("Hood trim", "%+.2f", hoodTrim);
    }

    private List<ShotMapSearch.Point> shots() {
        return launcher == null ? Collections.<ShotMapSearch.Point>emptyList() : ball == BallType.POLLEN ? pollenShots : nectarShots;
    }

    private double targetRpm() {
        return shots().isEmpty() ? (ball == BallType.POLLEN ? bench.pollenRpm : bench.nectarRpm) : shots().get(shotIndex).rpm;
    }

    private void applyServos() {
        double h = bench.hoodPosition;
        if (!shots().isEmpty()) {
            double mapped = launcher.pitchServo().map(Math.toRadians(shots().get(shotIndex).pitchDeg));
            if (Double.isFinite(mapped)) h = mapped;
        }
        if (hood != null) hood.setPosition(clip01(h + hoodTrim));
        if (compression != null) compression.setPosition(clip01(ball == BallType.POLLEN ? bench.pollenCompression : bench.nectarCompression));
    }

    // ---------------------------------------------------------------- turret
    private void turretLoop(double dt) {
        boolean combo = gamepad2.back;
        if (edge(9, combo && gamepad2.a)) { travel.zero(); note = "Turret zeroed at its mark"; }
        if (edge(10, combo && gamepad2.x)) { turretSign = -turretSign; saveSigns(); }
        if (edge(11, combo && gamepad2.y)) { aimSign = -aimSign; aim.reset(); saveSigns(); }

        double tx = targetTx();
        VisionAimController.Output out = aim.update(Double.isFinite(tx), tx, dt);
        double s = stick(gamepad2.left_stick_x), rate = s * TURRET_STICK_DEG_PER_SEC;
        boolean auto = s == 0 && gamepad2.left_trigger > 0.3;
        if (auto) rate = aimSign * out.demand * TURRET_FULL_DEG_PER_SEC;
        double allowed = travel.step(rate, dt);
        if (turretCr != null) turretCr.setPower(clip(turretSign * allowed / TURRET_FULL_DEG_PER_SEC));
        if (turretServo != null) turretServo.setPosition(clip01(0.5 + turretSign * travel.angleDeg() / TURRET_SPAN_DEG));

        telemetry.addData("Turret", "%s%.0f deg%s | %s", turretCr != null ? "about " : "", travel.angleDeg(), travel.atLimit() ? " AT LIMIT" : "",
                !Double.isFinite(tx) ? "no tag" : out.locked ? "LOCKED" : String.format(Locale.US, "tag %.1f deg off", tx));
    }

    /** Degrees to this alliance's nearest HIVE tag (+ = right), or NaN. One pipeline; the IDs are filtered here. */
    private double targetTx() {
        AllianceColor a = MatchSetup.alliance();
        if (limelight == null || a == AllianceColor.UNKNOWN) return Double.NaN;
        LLResult r = limelight.getLatestResult();
        if (r == null || !r.isValid() || r.getStaleness() > 100 || r.getFiducialResults() == null) return Double.NaN;
        int first = a == AllianceColor.RED ? 30 : 38;
        double best = Double.NaN;
        for (LLResultTypes.FiducialResult t : r.getFiducialResults()) {
            int id = t.getFiducialId();
            double x = (CAMERA_UPSIDE_DOWN ? -1 : 1) * t.getTargetXDegrees();
            if (id >= first && id < first + 8 && !(Math.abs(x) >= Math.abs(best))) best = x;
        }
        return best;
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
            if (s instanceof PwmControl) { ((PwmControl) s).setPwmRange(AXON); ((PwmControl) s).setPwmDisable(); }
            return s;
        } catch (RuntimeException e) { missing.add(name); return null; }
    }

    private static List<ShotMapSearch.Point> sorted(BallType type) {
        List<ShotMapSearch.Point> p;
        try { p = ShotMapSearch.parse(BringUpStorage.shots(type)); } catch (RuntimeException bad) { p = new ArrayList<ShotMapSearch.Point>(); }
        Collections.sort(p, (a, b) -> Double.compare(a.rangeInches, b.rangeInches));
        return p;
    }

    private void loadSigns() {
        String t = BringUpStorage.read(SAVE_FILE);
        if (t == null) return;
        if (t.contains("turretSign=-1")) turretSign = -1;
        if (t.contains("aimSign=-1")) aimSign = -1;
    }

    private void saveSigns() {
        note = BringUpStorage.write(SAVE_FILE, "turretSign=" + turretSign + "\naimSign=" + aimSign + "\n") ? "Direction saved" : "Direction changed (NOT saved)";
    }

    private boolean edge(int i, boolean now) { boolean p = now && !was[i]; was[i] = now; return p; }
    private static void set(DcMotor m, double p) { if (m != null) m.setPower(p); }
    private static double stick(double v) { return Math.abs(v) < 0.05 ? 0 : v; }
    private static double clip(double v) { return Math.max(-1, Math.min(1, v)); }
    private static double clip01(double v) { return Math.max(0, Math.min(1, v)); }
}
