package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.match.AllianceColor;
import org.firstinspires.ftc.teamcode.turret.CrTurretDrive;
import org.firstinspires.ftc.teamcode.turret.EncoderTurretCalibration;
import org.firstinspires.ftc.teamcode.turret.TurretCap;
import org.firstinspires.ftc.teamcode.turret.PositionalTurretController;
import org.firstinspires.ftc.teamcode.turret.PositionalTurretFeedback;
import org.firstinspires.ftc.teamcode.turret.TurretAimSolver;
import org.firstinspires.ftc.teamcode.turret.TurretFeedbackCalibration;
import org.firstinspires.ftc.teamcode.turret.TurretHardwareConfig;
import org.firstinspires.ftc.teamcode.vision.hive.HiveFieldModel;
import org.firstinspires.ftc.teamcode.vision.hive.HiveTagMap;
import org.firstinspires.ftc.teamcode.vision.hive.HiveTargetSelector;
import org.firstinspires.ftc.teamcode.vision.hive.TagObservation;
import org.firstinspires.ftc.teamcode.turret.TurretTravel;
import org.firstinspires.ftc.teamcode.turret.VisionAimController;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Turret and Limelight. The camera rides on the turret.
 *
 * <p><b>With the Axon 4th-wire feedback</b> (an AnalogInput named {@value #FEEDBACK_NAME}, calibrated and verified in
 * "Turret Feedback Calibration"): the angle is MEASURED ({@link PositionalTurretFeedback}), aiming uses
 * {@link #aimMeasured} (camera for fine aim, the learned field model when the tag is out of view, chassis assist near
 * the limits), and bad feedback stops the turret.
 *
 * <p><b>CR pinion + AndyMark absolute encoder</b> (servo configured as a Continuous Rotation Servo, AnalogInput
 * {@value #ENCODER_NAME}, calibrated and verified in "Dec 8 CR Turret Cal (not used by Match)"): same aiming, the angle comes
 * from the encoder and {@link CrTurretDrive} turns the wanted angle into CR power every loop. Without a trusted angle
 * the CR power is 0 (it is never driven blind).
 *
 * <p><b>Without either</b>: the angle is only what was commanded. The competition TeleOp then holds the turret straight
 * ({@link #feedbackReady()} is false). The older {@link #move} path is kept for the tuning OpMode's sign checks.
 *
 * <p>Tag choice for both: {@link HiveTargetSelector} (our alliance's CELLs only, lock with hysteresis, stale frames
 * rejected, up/down CELL belief).
 */
public final class MatchTurret {
    public static final PwmControl.PwmRange AXON = new PwmControl.PwmRange(500, 2500, 20000);
    private static final double FULL = 210, LOST_SEC = 1.5;
    public static final String FEEDBACK_NAME = "turretFeedback", FEEDBACK_FILE = "biobuzz_turret_feedback.txt";
    public static final String ENCODER_NAME = TurretHardwareConfig.ENCODER_NAME, ENCODER_FILE = "biobuzz_turret_encoder.txt";

    public enum AimMode { HOLD_CENTER, MANUAL, AUTO }

    private AnalogInput feedbackInput;
    private final TurretFeedbackCalibration feedbackCal;
    private PositionalTurretFeedback feedback;
    private PositionalTurretController control;
    private TurretAimSolver solver;
    private final HiveTargetSelector selector;
    private final HiveFieldModel field = new HiveFieldModel();
    private HiveTargetSelector.Result target = new HiveTargetSelector.Result();
    private HiveTagMap.Cell lastCell;
    private TurretAimSolver.Output assist = new TurretAimSolver.Output();
    private PositionalTurretController.Output lastControl = new PositionalTurretController.Output();
    // CR pinion + encoder
    private AnalogInput encoderInput;
    private final EncoderTurretCalibration encoderCal;
    private CrTurretDrive crDrive;
    private double crTarget = Double.NaN;
    private String crStatus = "";

    private final MatchSettings settings;
    private final VisionAimController aim = new VisionAimController();
    private final TurretTravel travel;
    private CRServo cr;
    private Servo servo;
    private Limelight3A camera;
    private int group = -1, onlyTag = -1, centralTag = -1;
    private double centralDeg, hiveDeg = Double.NaN;
    private double sinceTag = 99;
    private boolean locked;

    /** Degrees to the tag (+ = right), NaN if none. */
    public double txDeg = Double.NaN;
    /** Inches from the camera to the tag, NaN if none. */
    public double rangeIn = Double.NaN;

    public MatchTurret(HardwareMap map, MatchSettings settings, List<String> missing) {
        this.settings = settings;
        try { cr = map.get(CRServo.class, TurretHardwareConfig.SERVO_NAME); cr.setPower(0); }
        catch (RuntimeException notContinuous) {
            cr = null;
            try {
                servo = map.get(Servo.class, TurretHardwareConfig.SERVO_NAME);
                if (servo instanceof PwmControl) { ((PwmControl) servo).setPwmRange(AXON); ((PwmControl) servo).setPwmDisable(); }
            } catch (RuntimeException e) { missing.add(TurretHardwareConfig.SERVO_NAME); }
        }
        if (cr instanceof PwmControl) ((PwmControl) cr).setPwmRange(AXON);
        try { camera = map.get(Limelight3A.class, "limelight"); camera.pipelineSwitch(0); camera.start(); }
        catch (RuntimeException e) { camera = null; missing.add("limelight"); }
        // Positional: the servo's own travel is the limit. Continuous: only an estimate, so stop well short.
        travel = new TurretTravel(TurretCap.limit(cr != null ? 105 : Math.max(10, Math.min(130, settings.turretSpanDeg / 2 - 3))));

        HiveTargetSelector.Config vc = new HiveTargetSelector.Config();
        vc.cameraSign = settings.cameraSign;
        vc.cameraYawOffsetDeg = settings.cameraYawOffsetDeg;
        vc.cameraPitchDeg = settings.cameraPitchDeg;
        selector = new HiveTargetSelector(vc);
        field.cameraForwardIn = settings.cameraForwardIn;

        // Measured angle: only with a positional servo, the feedback wire in the config, and a usable calibration.
        feedbackCal = TurretFeedbackCalibration.fromText(BringUpStorage.read(FEEDBACK_FILE));
        try { feedbackInput = map.get(AnalogInput.class, FEEDBACK_NAME); } catch (RuntimeException e) { feedbackInput = null; }
        if (servo != null && feedbackInput != null && feedbackCal.usable()) {
            feedback = new PositionalTurretFeedback(feedbackCal, feedbackInput.getMaxVoltage());
            control = new PositionalTurretController(Math.max(feedbackCal.minDeg, -TurretCap.deg()), Math.min(feedbackCal.maxDeg, TurretCap.deg()));
            TurretAimSolver.Config sc = new TurretAimSolver.Config();
            sc.minDeg = Math.max(feedbackCal.minDeg, -TurretCap.deg());
            sc.maxDeg = Math.min(feedbackCal.maxDeg, TurretCap.deg());
            solver = new TurretAimSolver(sc);
        }
        // CR pinion: measured angle from the AndyMark encoder on the turret.
        encoderCal = EncoderTurretCalibration.fromText(BringUpStorage.read(ENCODER_FILE));
        try { encoderInput = map.get(AnalogInput.class, ENCODER_NAME); } catch (RuntimeException e) { encoderInput = null; }
        if (cr != null && encoderInput != null && encoderCal.usable()) {
            feedback = new PositionalTurretFeedback(encoderCal, encoderInput.getMaxVoltage());
            control = new PositionalTurretController(Math.max(encoderCal.minDeg, -TurretCap.deg()), Math.min(encoderCal.maxDeg, TurretCap.deg()));
            TurretAimSolver.Config sc = new TurretAimSolver.Config();
            sc.minDeg = Math.max(encoderCal.minDeg, -TurretCap.deg());
            sc.maxDeg = Math.min(encoderCal.maxDeg, TurretCap.deg());
            solver = new TurretAimSolver(sc);
            crDrive = new CrTurretDrive();
        }
    }

    private boolean verified() { return crDrive != null ? encoderCal.verified : feedbackCal.verified; }

    // ---------------------------------------------------------------- measured-angle turret
    /** Why the turret is (or is not) under measured control, for the screen. */
    public String feedbackStatus() {
        if (cr != null) {
            if (encoderInput == null) return "CR TURRET STOPPED: add AnalogInput \"" + ENCODER_NAME + "\" (AndyMark encoder) to the config";
            if (!encoderCal.usable()) return "CR TURRET STOPPED: encoder not calibrated (Setup 8): " + encoderCal.problems().get(0);
            if (!encoderCal.verified) return "CR TURRET STOPPED: calibrated but not verified (Setup 8, last page)";
            return feedback.describe() + (crStatus.isEmpty() ? "" : " | " + crStatus);
        }
        if (servo == null) return "no turret servo";
        if (feedbackInput == null) return "NO FEEDBACK: add AnalogInput \"" + FEEDBACK_NAME + "\" (Axon 4th wire) to the config";
        if (!feedbackCal.usable()) return "FEEDBACK NOT CALIBRATED: " + feedbackCal.problems().get(0);
        if (!feedbackCal.verified) return "FEEDBACK CALIBRATED BUT NOT VERIFIED (Turret Feedback Calibration, last page)";
        return feedback.describe();
    }

    /** Measured closed-loop control is allowed: calibrated, verified, and the feedback is healthy now. */
    public boolean feedbackReady() { return feedback != null && verified() && feedback.ok() && (crDrive == null || !crDrive.faulted()); }

    /** Reads the feedback wire. Call once per loop before {@link #aimMeasured}. */
    public void readFeedback(double nowSec) {
        if (feedback == null) return;
        double v;
        try { v = (crDrive != null ? encoderInput : feedbackInput).getVoltage(); } catch (RuntimeException e) { feedback.noReading(nowSec); return; }
        feedback.update(v, nowSec);
    }

    public double measuredDeg() { return feedback == null ? Double.NaN : feedback.angleDeg(); }

    public HiveTargetSelector.Result target() { return target; }

    /** Chassis turn the turret is asking for (deg/s, + = left); 0 = none. */
    public double chassisAssistDegPerSec() { return assist.chassisDegPerSec; }

    public void emergencyStop() {
        if (control != null) control.emergencyStop();
        if (cr != null) cr.setPower(0);
        crTarget = Double.NaN;
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmDisable();
    }

    /** Releases {@link #emergencyStop()}; also clears a latched "not following" or wrong-direction fault. */
    public void clearEmergencyStop() {
        if (control != null) control.clearStop();
        if (crDrive != null) crDrive.reset();
        if (feedback != null) feedback.commanded(Double.NaN);
        crTarget = Double.NaN;
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmEnable();
    }

    /** Same as {@link #clearEmergencyStop()} (the name the Dec 8 CR turret code used). */
    public void clearStop() { clearEmergencyStop(); }

    /**
     * Measured-angle turret. Does nothing unless {@link #feedbackReady()} (the servo keeps its last command).
     *
     * @param manualLeftDegPerSec driver's turn rate for MANUAL, + = left
     * @param leadLeftDeg         aim this far left of the target (moving shots, driver trim)
     * @return status for the screen
     */
    public String aimMeasured(AimMode mode, double manualLeftDegPerSec, double leadLeftDeg, double robotX, double robotY,
                              double headingDeg, boolean localizationOk, boolean driverTurning, double dt) {
        assist = new TurretAimSolver.Output();
        if (feedback == null || !verified()) { if (cr != null) cr.setPower(0); return feedbackStatus(); }
        double measured = feedback.angleDeg(), vel = feedback.velocityDegPerSec();
        boolean ok = feedback.ok();
        PositionalTurretController.Output out;
        if (mode == AimMode.MANUAL) out = control.update(PositionalTurretController.Mode.MANUAL, manualLeftDegPerSec, ok, measured, vel, dt);
        else if (mode == AimMode.HOLD_CENTER) out = control.update(PositionalTurretController.Mode.HOLD_CENTER, 0, ok, measured, vel, dt);
        else {
            if (target.cell != null) lastCell = target.cell;
            HiveTagMap.Cell cell = target.cell != null ? target.cell : selector.upCell() != null ? selector.upCell() : lastCell;
            if (target.state == HiveTargetSelector.State.LOCKED && Double.isFinite(target.errorDeg)) {
                // Camera: fine aim. Teach the field model at the same time.
                if (ok && localizationOk) field.observe(target.cell, robotX, robotY, headingDeg, measured, target.errorDeg, target.horizontalIn);
                assist = solver.solve(measured + target.errorDeg + leadLeftDeg, measured, localizationOk, driverTurning, dt);
                out = control.update(PositionalTurretController.Mode.AUTO_CAMERA, target.errorDeg + leadLeftDeg, ok, measured, vel, dt);
            } else if (target.state != HiveTargetSelector.State.TARGET_DOWN && localizationOk && field.known(cell)) {
                // Out of view: point where the field model says the CELL is.
                assist = solver.solve(field.bearingDeg(cell, robotX, robotY, headingDeg) + leadLeftDeg, measured, true, driverTurning, dt);
                out = control.update(PositionalTurretController.Mode.AUTO_ANGLE, assist.commandDeg, ok, measured, vel, dt);
            } else out = control.update(PositionalTurretController.Mode.AUTO_ANGLE, Double.NaN, ok, measured, vel, dt);
        }
        lastControl = out;
        if (crDrive != null) {
            // CR: the loop runs every call; no trusted angle or a stop = no power.
            if (out.disable || !ok) { cr.setPower(0); if (out.disable) crTarget = Double.NaN; crStatus = out.status; }
            else {
                if (Double.isFinite(out.commandDeg)) crTarget = out.commandDeg;
                if (Double.isNaN(crTarget)) crTarget = measured;
                feedback.commanded(crTarget);
                CrTurretDrive.Output d = crDrive.update(encoderCal, crTarget, measured, vel, true, System.nanoTime() / 1e9);
                cr.setPower(d.power);
                crStatus = d.status;
            }
        } else if (out.disable) { if (servo instanceof PwmControl) ((PwmControl) servo).setPwmDisable(); }
        else if (Double.isFinite(out.commandDeg)) {
            servo.setPosition(Math.max(0, Math.min(1, feedbackCal.commandAtAngle(out.commandDeg))));
            feedback.commanded(out.commandDeg);
        }
        return String.format(Locale.US, "%s | %s%s%s%s", out.status, feedback.describe(), crDrive != null ? " | " + crStatus : "", out.atLimit ? " | AT LIMIT" : "",
                assist.assisting ? String.format(Locale.US, " | chassis assist %.0f deg/s", assist.chassisDegPerSec) : "");
    }

    public boolean continuous() { return cr != null; }

    /** Call at START, with the turret on its mark. */
    public void start() {
        travel.zero();
        if (servo != null) {
            servo.setPosition(0.5);
            if (servo instanceof PwmControl) ((PwmControl) servo).setPwmEnable();
        }
    }

    public void stop() {
        if (cr != null) cr.setPower(0);
        if (camera != null) camera.stop();
    }

    /** The turret is on its mark right now. */
    public void zero() { travel.zero(); }

    public double angleDeg() { return travel.angleDeg(); }

    public boolean locked() { return locked; }

    /** Tuning: flips what the code calls left and right, without changing how it follows a tag. */
    public void flipLeftRight() { settings.cameraSign = -settings.cameraSign; settings.turretSign = -settings.turretSign; }

    /** Which group of tags is being aimed at, -1 if none. */
    public int group() { return group; }

    /** Reads the camera. UNKNOWN alliance looks at either HIVE's tags (tuning only). */
    public void look(AllianceColor alliance) {
        txDeg = rangeIn = Double.NaN;
        centralTag = -1;
        centralDeg = 99;
        List<TagObservation> frame = new ArrayList<TagObservation>();
        double now = System.nanoTime() / 1e9;
        LLResult r = camera == null ? null : camera.getLatestResult();
        if (r != null && r.isValid() && r.getFiducialResults() != null) {
            double frameTime = now - r.getStaleness() / 1000.0;
            for (LLResultTypes.FiducialResult t : r.getFiducialResults()) {
                int id = t.getFiducialId();
                if (onlyTag >= 0 && id != onlyTag) continue;
                double x = Double.NaN, y = Double.NaN, z = Double.NaN;
                if (t.getTargetPoseCameraSpace() != null) {
                    Position p = t.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
                    x = p.x; y = p.y; z = p.z;
                }
                frame.add(new TagObservation(id, t.getTargetXDegrees(), t.getTargetYDegrees(), x, y, z, frameTime));
                if (HiveTagMap.ours(id, alliance) && Math.abs(t.getTargetXDegrees()) < centralDeg) { centralDeg = Math.abs(t.getTargetXDegrees()); centralTag = id; }
            }
        }
        target = selector.update(frame, now, alliance);
        group = target.cell == null ? -1 : target.cell.ordinal();
        // Older callers: + = right, only while locked on a fresh frame.
        if (target.state == HiveTargetSelector.State.LOCKED && Double.isFinite(target.errorDeg)) {
            txDeg = -(target.errorDeg - settings.cameraYawOffsetDeg);
            rangeIn = target.rangeIn;
        }
    }

    /**
     * Moves the turret. Call after {@link #look}.
     *
     * @param manualDegPerSec driver's turn rate, + = right; anything but 0 overrides tracking
     * @param track           follow the tag (ignored until the turret has been calibrated)
     * @param yawRateDeg      how fast the robot is turning, + = left: the turret turns back by the same amount
     * @param leftDeg         aim this far left of the tag
     */
    public void move(double manualDegPerSec, boolean track, double yawRateDeg, double leftDeg, double dt) {
        move(manualDegPerSec, track, yawRateDeg, leftDeg, dt, Double.NaN);
    }

    /**
     * As above, with the robot heading (deg, + = left, NaN if unknown). Each time the tag is seen the turret
     * remembers which way the HIVE is on the field; out of view, it keeps pointing that way as the robot turns
     * (as far as its travel allows) instead of going back to the middle.
     */
    public void move(double manualDegPerSec, boolean track, double yawRateDeg, double leftDeg, double dt, double headingDeg) {
        VisionAimController.Config c = new VisionAimController.Config();
        c.kP = Math.max(0, settings.aimGain) / FULL;
        c.kD = c.kP / 30;
        c.maxPower = 0.6;
        c.aimOffsetDeg = leftDeg;
        aim.setConfig(c);
        if (manualDegPerSec != 0) selector.reset();   // the driver is choosing: take whatever is in the middle afterwards
        boolean seen = Double.isFinite(txDeg);
        VisionAimController.Output out = aim.update(seen, txDeg, dt);
        sinceTag = seen ? 0 : sinceTag + dt;
        boolean auto = manualDegPerSec == 0 && track && settings.turretDone;
        locked = auto && out.locked;

        if (seen && Double.isFinite(headingDeg)) hiveDeg = headingDeg - travel.angleDeg() - txDeg;
        double rate = manualDegPerSec;
        if (auto && sinceTag < LOST_SEC) rate = out.demand * FULL + yawRateDeg;
        else if (auto && Double.isFinite(hiveDeg) && Double.isFinite(headingDeg)) {
            double want = headingDeg - hiveDeg;
            want = want - 360 * Math.round(want / 360);                       // the short way round
            want = Math.max(-travel.limitDeg, Math.min(travel.limitDeg, want));
            rate = Math.max(-120, Math.min(120, 4 * (want - travel.angleDeg())));
        } else if (auto) rate = Math.max(-60, Math.min(60, -3 * travel.angleDeg()));   // never seen: back to the middle
        drive(travel.step(rate, dt));
    }

    /**
     * Tuning only: this much power. Continuous pinion only. The battery is on the turret, so it only runs with a
     * measured angle, and never pushes further out past the hard cap ({@link TurretCap}).
     */
    public void raw(double power) {
        if (cr == null) return;
        if (!feedbackReady() || crDrive == null) { cr.setPower(0); return; }
        cr.setPower(clip(TurretCap.guard(power, measuredDeg(), encoderCal.powerSign > 0)));
    }

    /** raw() can move the turret (it needs a measured angle now that the battery is on the turret). */
    public boolean rawAllowed() { return cr != null && feedbackReady() && crDrive != null; }

    /** Stop where it is. */
    public void hold() { if (cr != null) cr.setPower(0); }

    /** Back to the centre mark (end of the auto, so TeleOp starts from it). */
    public void center(double dt) {
        locked = false;
        if (cr != null) {
            // CR: only with a trusted angle (closed loop to 0); otherwise no power. Never dead-reckoned.
            if (feedbackReady()) aimMeasured(AimMode.HOLD_CENTER, 0, 0, Double.NaN, Double.NaN, Double.NaN, false, false, dt);
            else cr.setPower(0);
            return;
        }
        if (servo != null && feedback != null && feedbackCal.usable()) {
            // Calibrated: go to the measured zero, and tell the feedback check so it can see the turret follow
            // (otherwise it keeps comparing with the last aimed angle and never recovers from NOT FOLLOWING).
            travel.zero();
            servo.setPosition(Math.max(0, Math.min(1, feedbackCal.commandAtAngle(0))));
            feedback.commanded(0);
            return;
        }
        drive(travel.step(Math.max(-90, Math.min(90, -4 * travel.angleDeg())), dt));
    }

    private void drive(double degPerSec) {
        // CR pinion: never driven from a dead-reckoned angle any more (it can run into the stops). Measured control
        // is aimMeasured/center; the tuning page keeps raw() for short, held jogs.
        if (cr != null) cr.setPower(0);
        if (servo != null) servo.setPosition(position(travel.angleDeg()));
    }

    private double position(double deg) { return Math.max(0, Math.min(1, 0.5 + settings.turretSign * deg / settings.turretSpanDeg)); }

    private static double clip(double v) { return Math.max(-1, Math.min(1, v)); }

    public String describe() {
        return String.format(Locale.US, "%s%.0f deg%s | %s", cr != null ? "about " : "", travel.angleDeg(), travel.atLimit() ? " AT LIMIT" : "",
                !Double.isFinite(txDeg) ? "no tag" : String.format(Locale.US, "%s%.1f deg off, %.0f in", locked ? "LOCKED " : "tags ", txDeg, rangeIn));
    }

    // ---------------------------------------------------------------- calibration (tuning OpMode)
    /** Lets the calibration wait without knowing about OpModes. */
    public interface Waiter { boolean sleep(long ms); }

    /**
     * Turret on its mark, robot still, one HIVE tag in view about 5 ft away. Moves a little each way and uses how
     * far the tag moved in the picture to learn the direction and the scale. Returns what happened.
     */
    public String calibrate(Waiter w) {
        // Watch one single tag the whole time: a different tag says nothing about which way the turret turned.
        onlyTag = -1;
        selector.reset();
        for (int i = 0; i < 20 && onlyTag < 0; i++) { look(AllianceColor.UNKNOWN); onlyTag = centralTag; if (!w.sleep(30)) return "Stopped"; }
        if (onlyTag < 0) return "FAILED: no HIVE tag in view";
        try { return measure(w); } finally { onlyTag = -1; selector.reset(); }
    }

    private String measure(Waiter w) {
        if (cr == null && servo == null) return "No turret servo";
        int sign = 1;
        double moved, used;
        travel.zero();
        if (servo != null) {
            double swing = 10 / settings.turretSpanDeg;
            servo.setPosition(0.5 - swing);
            if (!w.sleep(900)) return "Stopped";
            double a = averageTx(w);
            servo.setPosition(0.5 + swing);
            boolean ok = w.sleep(900);
            double b = ok ? averageTx(w) : Double.NaN;
            servo.setPosition(0.5);
            moved = b - a;
            used = 2 * swing;
        } else {
            // Small nudges, a little stronger each time, until the tag moves: that is the friction.
            double p1 = 0, m1 = 0;
            for (double p = 0.05; p <= 0.5 && p1 == 0; p += 0.04) {
                m1 = nudge(w, p);
                if (!Double.isFinite(m1)) return "FAILED: the tag was not visible the whole time";
                if (Math.abs(m1) >= 2) p1 = p;
            }
            if (p1 == 0) return "FAILED: the tag barely moved. Is the turret turning?";
            // One more, stronger: confirms the direction and gives the speed.
            moved = nudge(w, p1 + 0.06);
            if (!Double.isFinite(moved)) return "FAILED: the tag was not visible the whole time";
            if (Math.abs(moved) < 2 || moved * m1 < 0) return "FAILED: it did not turn the same way twice. Robot still? Try again.";
            double speed = Math.max(100, Math.min(400, (Math.abs(moved) - Math.abs(m1)) / 0.25 / 0.06));
            settings.turretMinPower = 0.9 * Math.max(0, p1 - Math.abs(m1) / 0.25 / speed);
            used = Math.abs(moved) / speed;
        }
        if (!Double.isFinite(moved)) return "FAILED: the tag was not visible the whole time";
        if (Math.abs(moved) < 2) return "FAILED: the tag barely moved. Is the turret turning?";
        // Turning right makes the tag slide left in the picture.
        if (moved > 0) sign = -1;
        double perUnit = Math.abs(moved) / used;
        if (servo != null && (perUnit < 40 || perUnit > 500)) return String.format(Locale.US, "FAILED: %.0f deg per servo travel makes no sense", perUnit);
        settings.turretSign = sign;
        if (servo != null) settings.turretSpanDeg = perUnit; else settings.turretDegPerSec = perUnit;
        settings.turretDone = true;
        settings.save();
        return servo != null ? String.format(Locale.US, "SAVED: turret reaches %.0f deg each way. Restart this OpMode to use the new limit.", perUnit / 2)
                : String.format(Locale.US, "SAVED: about %.0f deg/s at full power", perUnit);
    }

    /** Turns a little and back. Returns how far the tag moved in the picture, NaN if it was lost. */
    private double nudge(Waiter w, double power) {
        double a = averageTx(w);
        if (!Double.isFinite(a)) return Double.NaN;
        cr.setPower(power);
        boolean ok = w.sleep(250);
        cr.setPower(0);
        ok = ok && w.sleep(500);
        double b = ok ? averageTx(w) : Double.NaN;
        if (!ok) return Double.NaN;
        cr.setPower(-power);
        w.sleep(250);
        cr.setPower(0);
        w.sleep(500);
        return b - a;
    }

    /** One small turn to what the code thinks is RIGHT, then back, so a person can confirm it. */
    public void showRight(Waiter w) {
        if (servo != null) { servo.setPosition(position(15)); w.sleep(900); servo.setPosition(0.5); }
        if (cr != null) { double p = (settings.turretMinPower + Math.min(0.3, 40 / settings.turretDegPerSec)) * settings.turretSign; cr.setPower(p); w.sleep(250); cr.setPower(0); w.sleep(500); cr.setPower(-p); w.sleep(250); cr.setPower(0); }
    }

    private double averageTx(Waiter w) {
        double sum = 0;
        int n = 0;
        for (int i = 0; i < 12; i++) {
            look(AllianceColor.UNKNOWN);
            if (Double.isFinite(txDeg)) { sum += txDeg; n++; }
            if (!w.sleep(30)) return Double.NaN;
        }
        return n >= 6 ? sum / n : Double.NaN;
    }
}
