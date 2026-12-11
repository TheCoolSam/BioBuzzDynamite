package org.firstinspires.ftc.teamcode.setup;

import org.firstinspires.ftc.teamcode.turret.TurretCap;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.match.AllianceColor;
import org.firstinspires.ftc.teamcode.turret.CrTurretController;
import org.firstinspires.ftc.teamcode.turret.PositionalTurretController;
import org.firstinspires.ftc.teamcode.turret.PositionalTurretFeedback;
import org.firstinspires.ftc.teamcode.turret.TurretAimSolver;
import org.firstinspires.ftc.teamcode.turret.TurretFeedbackCalibration;
import org.firstinspires.ftc.teamcode.turret.TurretSetup;
import org.firstinspires.ftc.teamcode.turret.TurretUnwindPlanner;
import org.firstinspires.ftc.teamcode.turret.feedback.AbsoluteEncoderFeedback;
import org.firstinspires.ftc.teamcode.turret.feedback.AxonMultiTurnFeedback;
import org.firstinspires.ftc.teamcode.turret.feedback.FeedbackCrossCheck;
import org.firstinspires.ftc.teamcode.turret.feedback.PairedTurretAngle;
import org.firstinspires.ftc.teamcode.turret.feedback.TurretMeasurement;
import org.firstinspires.ftc.teamcode.vision.hive.HiveCalibration;
import org.firstinspires.ftc.teamcode.vision.hive.HiveTargeting;
import org.firstinspires.ftc.teamcode.vision.hive.PoseHistory;
import org.firstinspires.ftc.teamcode.vision.hive.TagObservation;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The turret, its feedback, the Limelight and HIVE targeting, as ONE owner, shared by BIOBUZZ Match and both autos.
 * Nothing else commands the turret servo in those OpModes.
 *
 * <p>Backend (Setup 4, {@link TurretSetup}): positional Axon (today, about +-70 deg), Axon CR + 4th wire, or Axon CR +
 * AndyMark am-5200. Chosen once at INIT from the saved setup; never switched during a match.
 *
 * <p>Without a trusted turret angle:
 * <ul>
 *   <li>Positional servo without feedback (today): the turret is commanded straight and the code treats its angle as
 *       0; the CHASSIS does the aiming (assist), only while the driver holds shoot and is not turning.</li>
 *   <li>CR backends with bad/unreferenced feedback: the turret is STOPPED (PWM off), never sent "back to centre",
 *       automatic shooting is blocked and chassis assist is cleared until it is re-referenced or recovers.</li>
 * </ul>
 */
public final class TurretSystem {
    public static final PwmControl.PwmRange AXON = new PwmControl.PwmRange(500, 2500, 20000);

    public enum Mode { AUTO, MANUAL, HOLD_CENTER }

    public static final class Request {
        public double nowSec, dt = 0.02;
        public AllianceColor alliance = AllianceColor.UNKNOWN;
        public Mode mode = Mode.AUTO;
        /** MANUAL: deg/s, + left. */
        public double manualDegPerSec;
        /** Moving-shot lead and driver trim, deg, + left. */
        public double leadLeftDeg;
        public double robotX = Double.NaN, robotY = Double.NaN, headingDeg = Double.NaN;
        public boolean localized;
        /** The driver is turning the chassis (assist must stay off). */
        public boolean driverTurning;
        /** The driver allows the chassis to help (holding shoot). */
        public boolean assistAllowed;
        /** Allowed lateral aim error at the opening, inches. */
        public double aimToleranceIn = 3.0;
        /**
         * R08: measured chassis motion (Pinpoint) for the turret feedforward and the unwind prediction. Yaw deg/s + left;
         * velocity in/s along the robot's front / left. Leave 0 if unknown (the turret then relies on feedback alone).
         */
        public double yawRateDegPerSec, vForwardInPerSec, vLeftInPerSec;
    }

    public static final class Aim {
        public TurretMeasurement measurement;
        public HiveTargeting.Result target = new HiveTargeting.Result();
        /** Turret angle used for aiming (measured, or 0 for a turret held straight); NaN = unknown. */
        public double turretDeg = Double.NaN, turretVelDegPerSec;
        /** Where the target is, turret degrees (+ left), with lead; NaN = none. */
        public double wantDeg = Double.NaN;
        public double errorDeg = Double.NaN, toleranceDeg = Double.NaN;
        public boolean aimOk;
        public String aimWhy = "no target";
        /** Chassis turn wanted, deg/s, + left (0 = none). Only non-zero while assist is allowed. */
        public double chassisDegPerSec;
        public String status = "", travel = "";
        /** The turret is within {@link #NEAR_LIMIT_DEG} of a limit, or the target is out of reach. */
        public boolean nearLimit;
        /** R07 planner state and the bearing rate fed forward (deg/s). */
        public TurretUnwindPlanner.State plan = TurretUnwindPlanner.State.IDLE;
        public double targetRateDegPerSec;
    }

    public static final double NEAR_LIMIT_DEG = 10;

    private final TurretSetup setup;
    private final List<String> missing;
    private Servo servo;
    private CRServo cr;
    private Limelight3A camera;
    private AnalogInput axonIn, encIn, pairIn;
    /** Optional power-up angle from the Axon + HexBore pair (Setup 4d). Null when off. */
    private PairedTurretAngle.Tracker pairing;
    private PairedTurretAngle.Config pairConfig;
    private String pairNote = "";
    private DcMotorEx quad;
    private AxonMultiTurnFeedback axon;
    private AbsoluteEncoderFeedback encoder;
    private FeedbackCrossCheck crossCheck;
    private CrTurretController crControl;
    private PositionalTurretFeedback posFeedback;
    private PositionalTurretController posControl;
    private TurretFeedbackCalibration posCal;
    private TurretAimSolver solver;
    /** R07: owns the physical turret command for measured turrets; the solver only supplies the chassis assist. */
    private TurretUnwindPlanner planner;
    private final HiveTargeting targeting;
    private final PoseHistory history = new PoseHistory(80);
    private TurretMeasurement measurement = TurretMeasurement.invalid(TurretMeasurement.Source.NONE, 0, false, "not read");
    private boolean stopped, pwmOn, controllerFault;
    private String controllerWhy = "";
    private double lastPower, rawQuadRate, lastRawQuad = Double.NaN, lastRawSec = Double.NaN;
    private final FeedbackFreeze freeze = new FeedbackFreeze();
    private String setupProblem = "";
    private double lastQuadCounts = Double.NaN;

    public TurretSystem(HardwareMap map, TurretSetup setup, HiveCalibration hive, List<String> missing) {
        this.setup = setup;
        this.missing = missing;
        targeting = new HiveTargeting(new HiveTargeting.Config(), hive);
        if (!setup.usable()) setupProblem = setup.problems().get(0);
        try { camera = map.get(Limelight3A.class, "limelight"); camera.pipelineSwitch(0); camera.start(); }
        catch (RuntimeException e) { camera = null; missing.add("limelight"); }

        if (setup.continuous()) {
            try {
                cr = map.get(CRServo.class, setup.servoName);
                cr.setDirection(setup.servoReversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);   // + power = LEFT
                if (cr instanceof PwmControl) { ((PwmControl) cr).setPwmRange(AXON); ((PwmControl) cr).setPwmDisable(); }
            } catch (RuntimeException e) { cr = null; missing.add(setup.servoName + " (Continuous Rotation Servo)"); }
            if (setup.backend == TurretSetup.Backend.AXON_CR_ANALOG || setup.crossCheckAxon && !setup.countsOnPairedEncoder()) {
                try { axonIn = map.get(AnalogInput.class, setup.axonFeedbackName); } catch (RuntimeException e) { axonIn = null; missing.add(setup.axonFeedbackName + " (Analog Input)"); }
                axon = new AxonMultiTurnFeedback(setup.axon);
            }
            if (setup.pairingOn()) {
                pairConfig = setup.pairedConfig();
                try { pairIn = map.get(AnalogInput.class, setup.pairedEncoderName); } catch (RuntimeException e) { pairIn = null; missing.add(setup.pairedEncoderName + " (Analog Input, HexBore encoder)"); }
                pairing = new PairedTurretAngle.Tracker(pairConfig);
            }
            if (setup.backend == TurretSetup.Backend.AXON_CR_ANDYMARK) {
                if (setup.encoder.usesAnalog()) try { encIn = map.get(AnalogInput.class, setup.encoderAnalogName); } catch (RuntimeException e) { encIn = null; missing.add(setup.encoderAnalogName + " (Analog Input)"); }
                if (setup.encoder.usesQuadrature()) try {
                    quad = map.get(DcMotorEx.class, setup.encoderQuadMotorName);
                    // Encoder-only port: never powered, never reset (a reset would silently move the reference).
                    quad.setPower(0);
                    quad.setZeroPowerBehavior(com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.FLOAT);
                    quad.setMode(com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                } catch (RuntimeException e) { quad = null; missing.add(setup.encoderQuadMotorName + " (motor port for the encoder)"); }
                encoder = new AbsoluteEncoderFeedback(setup.encoder);
                if (setup.crossCheckAxon && axon != null) crossCheck = new FeedbackCrossCheck(3, 8, 0.4);
            }
            if (setup.usable()) {
                CrTurretController.Config k = setup.effectiveControl();
                crControl = new CrTurretController(k);
                TurretAimSolver.Config sc = new TurretAimSolver.Config();
                sc.minDeg = k.softMinDeg; sc.maxDeg = k.softMaxDeg;
                solver = new TurretAimSolver(sc);
                planner = planner(k.softMinDeg, k.softMaxDeg);
            }
        } else {
            try {
                servo = map.get(Servo.class, setup.servoName);
                if (servo instanceof PwmControl) { ((PwmControl) servo).setPwmRange(AXON); ((PwmControl) servo).setPwmDisable(); }
            } catch (RuntimeException e) { servo = null; missing.add(setup.servoName); }
            posCal = TurretFeedbackCalibration.fromText(BringUpStorage.read(MatchTurret.FEEDBACK_FILE));
            try { axonIn = map.get(AnalogInput.class, MatchTurret.FEEDBACK_NAME); } catch (RuntimeException e) { axonIn = null; }
            if (servo != null && axonIn != null && posCal.usable() && posCal.verified) {
                posFeedback = new PositionalTurretFeedback(posCal, axonIn.getMaxVoltage());
                double lo = Math.max(posCal.minDeg, -TurretCap.deg()), hi = Math.min(posCal.maxDeg, TurretCap.deg());
                posControl = new PositionalTurretController(lo, hi);
                TurretAimSolver.Config sc = new TurretAimSolver.Config();
                sc.minDeg = lo; sc.maxDeg = hi;
                solver = new TurretAimSolver(sc);
                planner = planner(lo, hi);
            } else {
                // No measured angle: the chassis aims (turret straight). A wide "turret range" of 0 makes every target
                // need the chassis, which is exactly right here.
                TurretAimSolver.Config sc = new TurretAimSolver.Config();
                sc.minDeg = -1; sc.maxDeg = 1; sc.assistEnterFraction = 0.5; sc.assistExitFraction = 0.2; sc.assistGain = 3; sc.assistMaxDegPerSec = 120;
                solver = new TurretAimSolver(sc);
            }
        }
    }

    private static TurretUnwindPlanner planner(double min, double max) {
        TurretUnwindPlanner.Config pc = new TurretUnwindPlanner.Config();
        pc.minDeg = min; pc.maxDeg = max;
        if (!(min < 0 && max > 0 && max - min < 360)) return null;
        // Smaller turrets: keep the margins in proportion.
        double span = max - min;
        pc.approachMarginDeg = Math.min(pc.approachMarginDeg, span * 0.05);
        pc.switchHysteresisDeg = Math.min(pc.switchHysteresisDeg, span * 0.05);
        return new TurretUnwindPlanner(pc);
    }

    /**
     * Localization was reset (pose re-zeroed): transform HIVE memory into the new frame and drop pose history that is
     * in the old frame (R05). Pass null for an unknown old pose: memory is then forgotten.
     */
    public void localizationReset(double[] oldPose, double[] newPose) {
        history.clear();
        targeting.localizationReset(oldPose, newPose);
    }

    public TurretSetup setup() { return setup; }

    public HiveTargeting targeting() { return targeting; }

    /** True when this backend needs the driver to confirm the centre mark before the turret may move. */
    public boolean needsCentreConfirm() {
        if (setup.backend == TurretSetup.Backend.AXON_CR_ANALOG) return axon != null && (!axon.referenced() || pairing != null && pairing.faulted());
        if (setup.backend == TurretSetup.Backend.AXON_CR_ANDYMARK) return setup.encoder.mode == AbsoluteEncoderFeedback.Mode.QUADRATURE && !measurement.referenced;
        return false;
    }

    /** Moving faster than this (raw sensor rate) = a centre confirm is refused. */
    public static final double CONFIRM_MAX_DEG_PER_SEC = 3;

    /**
     * "The turret is on its centre mark now." Only for backends that NEED a hand reference (Axon CR, AndyMark
     * quadrature-only). Refused (with the reason) when the backend is absolute (its reference must never be
     * overwritten), when the turret is powered or moving, or when there is no reading. Returns what happened.
     */
    public String confirmCentre(double nowSec) {
        readFeedback(nowSec);
        if (!setup.continuous()) return "this turret needs no centre confirm";
        if (setup.backend == TurretSetup.Backend.AXON_CR_ANDYMARK && setup.encoder.mode != AbsoluteEncoderFeedback.Mode.QUADRATURE)
            return "REFUSED: the AndyMark analog is absolute; a hand confirm would overwrite its reference";
        if (pwmOn && Math.abs(lastPower - setup.control.neutral) > 0.02) return "REFUSED: turret is powered. Stop it (auto aim off / e-stop) first";
        double rate = setup.backend == TurretSetup.Backend.AXON_CR_ANALOG ? (axon == null ? Double.NaN : axon.rawTurretRateDegPerSec()) : rawQuadRate;
        if (!Double.isFinite(rate)) return "REFUSED: no feedback reading yet";
        if (Math.abs(rate) > CONFIRM_MAX_DEG_PER_SEC) return String.format(Locale.US, "REFUSED: turret moving (%.0f deg/s). Hold it still on the mark", rate);
        boolean ok = false;
        if (setup.backend == TurretSetup.Backend.AXON_CR_ANALOG && axon != null) ok = axon.referenceAt(0);
        if (setup.backend == TurretSetup.Backend.AXON_CR_ANDYMARK && encoder != null) ok = encoder.referenceAt(0, lastQuadCounts);
        if (ok && axon != null && setup.backend == TurretSetup.Backend.AXON_CR_ANDYMARK) axon.referenceAt(0);
        if (!ok) return "could not confirm: " + measurement.fault;
        if (pairing != null) pairing.manualCentre();
        if (crossCheck != null) crossCheck.clear();
        freeze.reset();
        // A confirm re-references the angle; it does NOT clear a stall or an emergency stop (those need Share).
        return "centre confirmed";
    }

    /** INIT loop: keep the feedback counting (it must see every turn before START). */
    public void initLoop(double nowSec) { readFeedback(nowSec); }

    public void start() {
        if (servo != null) {
            servo.setPosition(posCal != null && posCal.usable() ? clamp01(posCal.commandAtAngle(0)) : 0.5);
            if (servo instanceof PwmControl) ((PwmControl) servo).setPwmEnable();
        }
    }

    public void emergencyStop() {
        stopped = true;
        if (crControl != null) crControl.emergencyStop();
        if (posControl != null) posControl.emergencyStop();
        powerOff();
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmDisable();
    }

    /** Explicit operator release (driver 2 Share). Also the only way to clear a stall or a frozen-feedback latch. */
    public void clearEmergencyStop() {
        stopped = false;
        controllerFault = false;
        controllerWhy = "";
        freeze.reset();
        if (crControl != null) crControl.clearStop();
        if (posControl != null) posControl.clearStop();
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmEnable();
    }

    public boolean stopped() { return stopped; }

    public void stop() {
        powerOff();
        if (camera != null) camera.stop();
    }

    private void powerOff() {
        if (cr != null) { cr.setPower(0); if (cr instanceof PwmControl) ((PwmControl) cr).setPwmDisable(); }
        pwmOn = false;
        lastPower = 0;
    }

    /** The reading from the last {@link #initLoop} / {@link #update} / {@link #measure} (no new read). */
    public TurretMeasurement lastMeasurement() { return measurement; }

    /** Setup 4c only: read the feedback once this loop (no power change). */
    public TurretMeasurement measure(double nowSec) { return readFeedback(nowSec); }

    /**
     * Setup 4c only: apply a raw CR power (bounded by the setup's max power) after {@link #measure}. NaN, e-stop, no
     * CR servo or unusable feedback = power off. Never used by the match code.
     */
    public void applyRaw(double power) {
        if (stopped || cr == null || measurement == null || !measurement.usable() || !Double.isFinite(power)) { powerOff(); return; }
        double cap = setup.control.maxPower;
        double p = Math.max(-cap, Math.min(cap, power));
        // Battery on the turret: never push further out past the hard cap (+ power = LEFT = + angle).
        p = TurretCap.guard(p - setup.control.neutral, measurement.angleDeg, true) + setup.control.neutral;
        if (!pwmOn && cr instanceof PwmControl) ((PwmControl) cr).setPwmEnable();
        pwmOn = true;
        lastPower = p;
        cr.setPower(p);
    }

    /** True while the turret can neither be trusted nor driven (for the fault-domain report). */
    public boolean faulted() { return stopped || controllerFault || setup.continuous() && (cr == null || crControl == null); }

    public String faultWhy() {
        if (stopped) return "emergency stop";
        if (setup.continuous() && cr == null) return "CR servo missing";
        if (setup.continuous() && crControl == null) return "setup not usable: " + setupProblem;
        return controllerFault ? controllerWhy : "";
    }

    /**
     * Dead-sensor detector: while the turret is pushed above {@link #FROZEN_POWER}, the reading must move more than
     * {@link #FROZEN_DEG} within {@link #FROZEN_SEC}. A reading that stays put (or only jitters, as an unplugged analog
     * input can) while pushed that hard is a dead sensor, not a still turret. Kept short so a turret whose sensor dies
     * cannot swing far before it is stopped (the turret cap trusts the same reading). Pure logic.
     */
    public static final class FeedbackFreeze {
        public static final double FROZEN_SEC = 0.3, FROZEN_POWER = 0.25, FROZEN_DEG = 2.0;
        private double lo = Double.NaN, hi = Double.NaN, since = Double.NaN;
        private boolean latched;

        /** @return true while frozen; LATCHED until {@link #reset()} (re-reference or e-stop release). */
        public boolean update(double reading, double pushPower, double now) {
            if (latched) return true;
            if (!Double.isFinite(reading) || pushPower < FROZEN_POWER) { lo = hi = since = Double.NaN; return false; }
            if (Double.isNaN(since) || Math.max(hi, reading) - Math.min(lo, reading) > FROZEN_DEG) { lo = hi = reading; since = now; return false; }
            lo = Math.min(lo, reading); hi = Math.max(hi, reading);
            latched = now - since >= FROZEN_SEC;
            return latched;
        }

        public void reset() { lo = hi = since = Double.NaN; latched = false; }
    }

    // ---------------------------------------------------------------- feedback
    private TurretMeasurement readFeedback(double now) {
        TurretMeasurement secondary = null;
        if (setup.backend == TurretSetup.Backend.AXON_CR_ANALOG) {
            measurement = axon == null ? TurretMeasurement.invalid(TurretMeasurement.Source.AXON_CR_ANALOG, now, false, "no feedback")
                    : axon.update(axonIn == null ? Double.NaN : volts(axonIn), now);
            if (pairing != null && axon != null) measurement = paired(measurement, now);
        } else if (setup.backend == TurretSetup.Backend.AXON_CR_ANDYMARK) {
            double v = encIn == null ? Double.NaN : volts(encIn);
            double q = Double.NaN;
            if (quad != null) try { q = quad.getCurrentPosition(); } catch (RuntimeException e) { q = Double.NaN; }
            if (Double.isFinite(q) && Double.isFinite(lastRawQuad) && now - lastRawSec > 1e-3 && setup.encoder.countsPerRev > 0 && setup.encoder.encoderTurnsPerTurretTurn > 0) {
                double r = (q - lastRawQuad) / (now - lastRawSec) / setup.encoder.countsPerRev * 360 / setup.encoder.encoderTurnsPerTurretTurn;
                rawQuadRate += Math.min(1, (now - lastRawSec) / 0.08) * (r - rawQuadRate);
            }
            lastRawQuad = q; lastRawSec = now;
            lastQuadCounts = q;
            measurement = encoder.update(v, q, now);
            if (axon != null) secondary = axon.update(axonIn == null ? Double.NaN : volts(axonIn), now);
            if (crossCheck != null && crossCheck.update(measurement, secondary, now))
                measurement = TurretMeasurement.invalid(measurement.source, now, false, "AndyMark and Axon disagree: " + crossCheck.describe());
        } else if (posFeedback != null) {
            try { posFeedback.update(axonIn.getVoltage(), now); } catch (RuntimeException e) { posFeedback.noReading(now); }
            measurement = new TurretMeasurement(TurretMeasurement.Source.AXON_POSITIONAL, posFeedback.angleDeg(), posFeedback.velocityDegPerSec(), now,
                    posFeedback.ok(), true, posFeedback.ok() ? "" : posFeedback.describe());
        } else {
            measurement = TurretMeasurement.invalid(TurretMeasurement.Source.NONE, now, false, "no turret feedback: held straight");
        }
        // A reading that does not change at all while the turret is being pushed is a dead sensor, not a still turret.
        if (setup.continuous() && measurement.usable()
                && freeze.update(measurement.angleDeg, pwmOn ? Math.abs(lastPower - setup.control.neutral) : 0, now))
            measurement = TurretMeasurement.invalid(measurement.source, now, false, "FEEDBACK NOT MOVING while powered: sensor/wire? Turret stopped (driver 2 Share to retry)");
        return measurement;
    }

    /**
     * Axon + HexBore pairing (Setup 4d, off by default). Before a reference: once both sensors agree on one angle with
     * the turret still, the Axon count is referenced there (no centre mark needed). After: every loop the counted
     * angle is compared with a fresh solve; a lasting disagreement stops the turret until a hand confirm. Anything
     * the pair cannot settle leaves today's behaviour (centre mark + confirm) in charge.
     */
    private TurretMeasurement paired(TurretMeasurement m, double now) {
        double axonFrac = axon.lastShaftFraction();
        double encFrac = PairedTurretAngle.encoderFraction(pairConfig, pairIn == null ? Double.NaN : volts(pairIn));
        if (!axon.referenced()) {
            double at = pairing.beforeReference(axonFrac, encFrac, axon.rawTurretRateDegPerSec(), now);
            if (Double.isFinite(at) && axon.referenceAt(at)) {
                pairNote = String.format(Locale.US, "angle found by the Axon + encoder pair: %+.1f deg", at);
                freeze.reset();
                if (crossCheck != null) crossCheck.clear();
            }
            return m;
        }
        if (pairing.check(m.usable() ? m.angleDeg : Double.NaN, axonFrac, encFrac, now))
            return TurretMeasurement.invalid(m.source, now, false, pairing.warning());
        return m;
    }

    /** Pairing status for INIT telemetry: "" when off. */
    public String pairingStatus() {
        if (pairing == null) return setup.paired.enabled && !setup.pairingOn() && !setup.countsOnPairedEncoder() ? "pairing is ON but only works with the Axon CR backend" : "";
        String w = pairing.warning();
        if (!w.isEmpty()) return ">>> " + w;
        return pairNote.isEmpty() ? pairing.status() : pairNote + " | " + pairing.status();
    }

    /** The pairing has a warning the drivers must see. */
    public boolean pairingWarning() { return pairing != null && !pairing.warning().isEmpty(); }

    private static double volts(AnalogInput a) {
        try { return a.getVoltage(); } catch (RuntimeException e) { return Double.NaN; }
    }

    // ---------------------------------------------------------------- the loop
    public Aim update(Request r) {
        Aim a = new Aim();
        TurretMeasurement m = readFeedback(r.nowSec);
        a.measurement = m;
        boolean heldStraight = !setup.continuous() && posFeedback == null;
        a.turretDeg = m.usable() ? m.angleDeg : heldStraight && !stopped ? 0 : Double.NaN;
        a.turretVelDegPerSec = m.usable() ? m.velocityDegPerSec : 0;
        history.add(r.nowSec, r.robotX, r.robotY, r.headingDeg, a.turretDeg);

        // Camera -> targeting.
        List<TagObservation> frame = new ArrayList<TagObservation>();
        double capture = r.nowSec, frameId = Double.NaN;
        List<double[]> yprs = new ArrayList<double[]>();
        LLResult res = null;
        if (camera != null) try { res = camera.getLatestResult(); } catch (RuntimeException e) { res = null; }
        if (res != null && res.isValid() && res.getFiducialResults() != null) {
            double extra = Double.isFinite(targeting.calibration().extraLatencySec) ? targeting.calibration().extraLatencySec : 0;
            capture = r.nowSec - res.getStaleness() / 1000.0 - extra;
            try { frameId = res.getTimestamp(); } catch (RuntimeException e) { frameId = Double.NaN; }
            String axis = targeting.calibration().tagNormalAxis;
            for (LLResultTypes.FiducialResult t : res.getFiducialResults()) {
                double x = Double.NaN, y = Double.NaN, z = Double.NaN;
                double[] normal = null;
                if (t.getTargetPoseCameraSpace() != null) {
                    Position p = t.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
                    x = p.x; y = p.y; z = p.z;
                    if (axis != null && !axis.isEmpty() && t.getTargetPoseCameraSpace().getOrientation() != null) {
                        org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles o = t.getTargetPoseCameraSpace().getOrientation();
                        normal = TagObservation.normalFromYpr(o.getYaw(AngleUnit.DEGREES), o.getPitch(AngleUnit.DEGREES), o.getRoll(AngleUnit.DEGREES), axis);
                    }
                }
                frame.add(new TagObservation(t.getFiducialId(), t.getTargetXDegrees(), t.getTargetYDegrees(), x, y, z, capture).withNormal(normal));
                double[] ypr = {Double.NaN, Double.NaN, Double.NaN};
                if (t.getTargetPoseCameraSpace() != null && t.getTargetPoseCameraSpace().getOrientation() != null) {
                    org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles o = t.getTargetPoseCameraSpace().getOrientation();
                    ypr = new double[]{o.getYaw(AngleUnit.DEGREES), o.getPitch(AngleUnit.DEGREES), o.getRoll(AngleUnit.DEGREES)};
                }
                yprs.add(ypr);
            }
        }
        boolean newFrame = !(frameId == lastFrameId) && !frame.isEmpty();
        lastFrameId = frameId;
        lastFrame = frame; lastYpr = yprs; lastCapture = capture; lastFrameNew = newFrame;
        a.target = targeting.update(frame, capture, frameId, r.nowSec, history, new double[]{r.robotX, r.robotY, r.headingDeg, a.turretDeg}, r.localized, r.alliance);

        // Where to point.
        boolean hasTarget = Double.isFinite(a.target.turretAngleDeg);
        if (hasTarget) a.wantDeg = a.target.turretAngleDeg + r.leadLeftDeg;
        boolean headingOk = Double.isFinite(r.headingDeg);
        TurretAimSolver.Output so = new TurretAimSolver.Output();
        double searchDeg = a.target.searchTurretDeg;
        if (solver != null && r.mode == Mode.AUTO && Double.isFinite(a.turretDeg)) {
            double want = hasTarget ? a.wantDeg : searchDeg;
            so = solver.solve(want, a.turretDeg, headingOk, r.driverTurning || !r.assistAllowed, r.dt);
        }
        a.chassisDegPerSec = r.assistAllowed && !r.driverTurning && !stopped && Double.isFinite(a.turretDeg) ? so.chassisDegPerSec : 0;

        // R08: how fast the target bearing moves: counter-rotate the chassis yaw at once, plus translation parallax.
        double bearing = hasTarget ? a.wantDeg : searchDeg;
        a.targetRateDegPerSec = targetRate(r, bearing, a.target.horizontalIn);
        // R07: the planner owns the physical command (through zero, never across the rear sector).
        TurretUnwindPlanner.Output plan = null;
        if (planner != null && r.mode == Mode.AUTO && !stopped) {
            boolean fresh = a.target.source == HiveTargeting.Source.CAMERA && a.target.ageSec <= 0.15;
            plan = planner.update(bearing, hasTarget ? 1.0 : a.target.bearingSigmaDeg, a.targetRateDegPerSec, a.turretDeg, a.turretVelDegPerSec,
                    r.yawRateDegPerSec, fresh, false, controllerFault, r.nowSec, r.dt);
            so.commandDeg = plan.commandDeg;
            a.plan = plan.state;
        } else if (planner != null) {
            planner.reset();
            a.plan = r.mode == Mode.MANUAL ? TurretUnwindPlanner.State.MANUAL : TurretUnwindPlanner.State.IDLE;
        }
        planFf = plan != null ? plan.feedforwardDegPerSec : 0;
        planWhy = plan != null && TurretUnwindPlanner.blocksShot(plan.state) && hasTarget ? "turret " + plan.state.name().toLowerCase(Locale.US).replace('_', ' ') + (plan.why.isEmpty() ? "" : ": " + plan.why) : "";
        if (crControl != null && Double.isFinite(a.turretDeg)) {
            CrTurretController.Config k = crControl.config();
            a.nearLimit = so.outOfReach || (plan != null && plan.nearLimit) || a.turretDeg > k.softMaxDeg - NEAR_LIMIT_DEG || a.turretDeg < k.softMinDeg + NEAR_LIMIT_DEG;
        } else a.nearLimit = so.outOfReach;
        if (heldStraight && hasTarget && r.assistAllowed && !r.driverTurning && headingOk) {
            // Turret straight: chassis turns to null the error, smoothly (P with a cap; no jumps).
            a.chassisDegPerSec = Math.max(-120, Math.min(120, 4 * a.wantDeg));
        }

        // Drive the turret.
        String drive;
        if (stopped) drive = "EMERGENCY STOP (driver 2 Share releases)";
        else if (setup.continuous()) drive = driveCr(r, a, so, hasTarget, searchDeg);
        else drive = drivePositional(r, a, so, hasTarget, searchDeg);

        // Aim verdict.
        a.toleranceDeg = Double.isFinite(a.target.horizontalIn) && a.target.horizontalIn > 6
                ? Math.max(0.8, Math.min(4, Math.toDegrees(Math.atan2(r.aimToleranceIn, a.target.horizontalIn)))) : 2;
        a.errorDeg = hasTarget && Double.isFinite(a.turretDeg) ? a.wantDeg - a.turretDeg : Double.NaN;
        String why;
        if (stopped) why = "turret e-stop";
        else if (setup.continuous() && (cr == null || crControl == null)) why = cr == null ? "turret servo missing" : "turret setup not usable: " + setupProblem;
        else if (controllerFault) why = "turret fault: " + controllerWhy;
        else if (!Double.isFinite(a.turretDeg)) why = "turret angle unknown: " + m.fault;
        else if (!a.target.shootable) why = a.target.notShootableWhy;
        else if (!planWhy.isEmpty()) why = planWhy;
        else if (!(Math.abs(a.errorDeg) <= a.toleranceDeg)) why = String.format(Locale.US, "aiming (%.1f deg off, need %.1f)", a.errorDeg, a.toleranceDeg);
        else if (Math.abs(a.turretVelDegPerSec) > 40) why = "turret still moving";
        else why = "";
        a.aimOk = why.isEmpty();
        a.aimWhy = why;
        a.status = String.format(Locale.US, "%s | %s | %s", setup.backend, drive, m.describe());
        a.travel = setup.travelDescribe();
        return a;
    }

    private double planFf;
    private List<TagObservation> lastFrame = new ArrayList<TagObservation>();
    private List<double[]> lastYpr = new ArrayList<double[]>();
    private double lastCapture = Double.NaN, lastFrameId = Double.NaN;
    private boolean lastFrameNew;

    /** Setup 6 validation: the last camera frame (camera-space tags), their raw yaw/pitch/roll, capture estimate. */
    public List<TagObservation> lastFrame() { return lastFrame; }

    public List<double[]> lastYpr() { return lastYpr; }

    public double lastCaptureSec() { return lastCapture; }

    /** Limelight frame identity of the last frame (result timestamp), NaN if unknown. */
    public double lastFrameId() { return lastFrameId; }

    /** The last update() saw a frame it had not seen before. */
    public boolean lastFrameNew() { return lastFrameNew; }
    private String planWhy = "";

    /**
     * Bearing rate, deg/s: -yaw + (py*vx - px*vy)/r^2 with the target at (px, py) from the pivot (robot frame).
     * Without a range (or localization), only the yaw term: conservative.
     */
    public static double targetRate(Request r, double bearingDeg, double rangeIn) {
        double yaw = Double.isFinite(r.yawRateDegPerSec) ? r.yawRateDegPerSec : 0;
        double rate = -yaw;
        if (Double.isFinite(bearingDeg) && Double.isFinite(rangeIn) && rangeIn > 12 && r.localized
                && Double.isFinite(r.vForwardInPerSec) && Double.isFinite(r.vLeftInPerSec)) {
            double b = Math.toRadians(bearingDeg), px = rangeIn * Math.cos(b), py = rangeIn * Math.sin(b);
            rate += Math.toDegrees((py * r.vForwardInPerSec - px * r.vLeftInPerSec) / (rangeIn * rangeIn));
        }
        return Math.max(-720, Math.min(720, rate));
    }

    private String driveCr(Request r, Aim a, TurretAimSolver.Output so, boolean hasTarget, double searchDeg) {
        if (cr == null || crControl == null) { powerOff(); return cr == null ? "no CR servo" : "SETUP NOT USABLE: " + setupProblem; }
        CrTurretController.Mode mode;
        double value;
        if (r.mode == Mode.MANUAL) { mode = CrTurretController.Mode.MANUAL_VELOCITY; value = r.manualDegPerSec; }
        else if (r.mode == Mode.HOLD_CENTER) { mode = CrTurretController.Mode.POSITION; value = 0; }
        else if (Double.isFinite(so.commandDeg)) { mode = CrTurretController.Mode.POSITION; value = so.commandDeg; }
        else { mode = CrTurretController.Mode.HOLD; value = 0; }
        CrTurretController.Output o = crControl.update(mode, value, mode == CrTurretController.Mode.POSITION && r.mode == Mode.AUTO ? planFf : 0, a.measurement, r.dt);
        controllerFault = o.fault;
        controllerWhy = o.fault ? o.status : "";
        if (o.fault || !a.measurement.usable()) { powerOff(); return o.status; }
        if (!pwmOn && cr instanceof PwmControl) { ((PwmControl) cr).setPwmEnable(); }
        pwmOn = true;
        // Belt and braces for the battery on the turret: nothing pushes further out past the hard cap.
        double power = TurretCap.guard(o.power - setup.control.neutral, a.measurement.angleDeg, true) + setup.control.neutral;
        lastPower = power;   // already bounded by the controller AFTER neutral/friction
        cr.setPower(power);
        return o.status + (hasTarget ? "" : Double.isFinite(searchDeg) ? " (looking toward the HIVE)" : " (no HIVE seen yet: holding)");
    }

    private String drivePositional(Request r, Aim a, TurretAimSolver.Output so, boolean hasTarget, double searchDeg) {
        if (servo == null) return "no turret servo";
        if (posControl == null) {
            servo.setPosition(0.5);
            return "HELD STRAIGHT (no feedback): chassis aims while you hold shoot";
        }
        PositionalTurretController.Output o;
        double meas = a.measurement.usable() ? a.measurement.angleDeg : Double.NaN, vel = a.measurement.usable() ? a.measurement.velocityDegPerSec : 0;
        boolean ok = a.measurement.usable();
        if (r.mode == Mode.MANUAL) o = posControl.update(PositionalTurretController.Mode.MANUAL, r.manualDegPerSec, ok, meas, vel, r.dt);
        else if (r.mode == Mode.HOLD_CENTER) o = posControl.update(PositionalTurretController.Mode.HOLD_CENTER, 0, ok, meas, vel, r.dt);
        else o = posControl.update(PositionalTurretController.Mode.AUTO_ANGLE, so.commandDeg, ok, meas, vel, r.dt);
        if (o.disable) { if (servo instanceof PwmControl) ((PwmControl) servo).setPwmDisable(); }
        else if (Double.isFinite(o.commandDeg)) {
            servo.setPosition(clamp01(posCal.commandAtAngle(o.commandDeg)));
            posFeedback.commanded(o.commandDeg);
        }
        return o.status + (hasTarget ? "" : Double.isFinite(searchDeg) ? " (looking toward the HIVE)" : "");
    }

    private static double clamp01(double v) { return Math.max(0, Math.min(1, v)); }
}
