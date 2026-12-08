package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.turret.feedback.AbsoluteEncoderFeedback;
import org.firstinspires.ftc.teamcode.turret.feedback.AxonMultiTurnFeedback;

import java.io.IOException;
import java.io.StringReader;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Properties;

/**
 * Which turret hardware is installed and its calibration, written by Setup 4 and read by every competition OpMode.
 * Pure logic (text in, text out); saved with a revision number. Nothing here is assumed: an unmeasured value stays
 * NaN and {@link #problems()} says so.
 *
 * <p>The backend is chosen explicitly. The code never switches between incompatible sources during a match.
 */
public final class TurretSetup {
    public static final int REVISION = 1;
    public static final String FILE = "biobuzz_turret_setup.txt";

    public enum Backend {
        /** Axon in SERVO mode (today's robot): about +-70 deg. Does NOT meet the 250 deg requirement. */
        POSITIONAL_SERVO,
        /** Axon in CR mode, its 4th wire counted over many turns. Needs the centre mark at every INIT. */
        AXON_CR_ANALOG,
        /** Axon in CR mode, AndyMark am-5200 on the turret. Absolute analog and/or quadrature, see encoderMode. */
        AXON_CR_ANDYMARK
    }

    public int revision = REVISION;
    public Backend backend = Backend.POSITIONAL_SERVO;
    public String servoName = "pinion", axonFeedbackName = "turretFeedback", encoderAnalogName = "turretEncoder", encoderQuadMotorName = "turretQuad";
    public final AxonMultiTurnFeedback.Config axon = new AxonMultiTurnFeedback.Config();
    public final AbsoluteEncoderFeedback.Config encoder = new AbsoluteEncoderFeedback.Config();
    public final CrTurretController.Config control = new CrTurretController.Config();
    /** Axon single-turn reading with the turret on its centre mark (for the optional estimate reference). */
    public double axonZeroShaftFraction = Double.NaN;
    /** Measured hard stops / cable limits, deg. Soft limits are kept inside these by {@link #LIMIT_MARGIN_DEG}. */
    public double physicalMinDeg = Double.NaN, physicalMaxDeg = Double.NaN;
    /** Measured in Setup 4. Until all are true the competition code uses the conservative limits. */
    public boolean directionVerified, ratioVerified, limitsVerified, neutralCalibrated;
    /** CR servo direction: true if a positive power turned the turret RIGHT (Setup 4b flips it so + = LEFT). */
    public boolean servoReversed;
    /** Also read the Axon 4th wire when the AndyMark is primary, and compare (diagnostics only). */
    public boolean crossCheckAxon;

    public static final double LIMIT_MARGIN_DEG = 8, UNVERIFIED_LIMIT_DEG = 45;

    public boolean continuous() { return backend != Backend.POSITIONAL_SERVO; }

    public List<String> problems() {
        List<String> p = new ArrayList<String>();
        if (revision != REVISION) { p.add("turret setup revision " + revision + " is not " + REVISION + ": run Setup 4"); return p; }
        if (backend == Backend.AXON_CR_ANALOG) for (String s : axon.problems()) p.add("Axon feedback: " + s);
        if (backend == Backend.AXON_CR_ANDYMARK) for (String s : encoder.problems()) p.add("AndyMark encoder: " + s);
        if (continuous()) {
            if (!neutralCalibrated) p.add("CR neutral / friction not calibrated (Setup 4)");
            if (!directionVerified) p.add("direction not verified (Setup 4)");
            for (String s : control.problems()) p.add("controller: " + s);
        }
        return p;
    }

    public boolean usable() { return problems().isEmpty(); }

    /**
     * Controller limits actually used: inside the measured physical limits by the margin, or a conservative
     * +-{@value #UNVERIFIED_LIMIT_DEG} deg until the limits have been measured.
     */
    public CrTurretController.Config effectiveControl() {
        CrTurretController.Config k = copy(control);
        if (limitsVerified && Double.isFinite(physicalMinDeg) && Double.isFinite(physicalMaxDeg)) {
            k.softMinDeg = Math.max(control.softMinDeg, physicalMinDeg + LIMIT_MARGIN_DEG);
            k.softMaxDeg = Math.min(control.softMaxDeg, physicalMaxDeg - LIMIT_MARGIN_DEG);
        } else {
            k.softMinDeg = Math.max(control.softMinDeg, -UNVERIFIED_LIMIT_DEG);
            k.softMaxDeg = Math.min(control.softMaxDeg, UNVERIFIED_LIMIT_DEG);
        }
        if (!(k.softMinDeg < 0)) k.softMinDeg = -1;
        if (!(k.softMaxDeg > 0)) k.softMaxDeg = 1;
        return k;
    }

    private static CrTurretController.Config copy(CrTurretController.Config s) {
        CrTurretController.Config k = new CrTurretController.Config();
        k.softMinDeg = s.softMinDeg; k.softMaxDeg = s.softMaxDeg; k.kP = s.kP; k.kV = s.kV; k.kD = s.kD; k.kS = s.kS; k.neutral = s.neutral;
        k.maxPower = s.maxPower; k.maxVelDegPerSec = s.maxVelDegPerSec; k.maxAccelDegPerSec2 = s.maxAccelDegPerSec2;
        k.brakeDegPerSec2 = s.brakeDegPerSec2; k.holdBandDeg = s.holdBandDeg; k.stallPower = s.stallPower;
        k.stallMinDegPerSec = s.stallMinDegPerSec; k.stallSec = s.stallSec;
        return k;
    }

    public String describe() {
        switch (backend) {
            case POSITIONAL_SERVO: return "positional Axon (servo mode): about +-70 deg, does NOT reach 250 deg";
            case AXON_CR_ANALOG: return "Axon CR + 4th wire (multi-turn, centre mark at INIT)";
            default: return "Axon CR + AndyMark am-5200 (" + encoder.mode + ")";
        }
    }

    // ---------------------------------------------------------------- text
    public String toText() {
        StringBuilder b = new StringBuilder("# Turret setup (Setup 4)\n");
        put(b, "revision", revision); put(b, "backend", backend.name());
        put(b, "servoName", servoName); put(b, "axonFeedbackName", axonFeedbackName); put(b, "encoderAnalogName", encoderAnalogName); put(b, "encoderQuadMotorName", encoderQuadMotorName);
        put(b, "axon.ratio", axon.servoTurnsPerTurretTurn); put(b, "axon.voltsStart", axon.voltsAtTurnStart); put(b, "axon.voltsEnd", axon.voltsAtTurnEnd);
        put(b, "axon.sign", axon.sign); put(b, "axon.maxShaftTurnsPerSec", axon.maxShaftTurnsPerSec); put(b, "axon.allowEstimateReference", axon.allowEstimateReference);
        put(b, "axon.zeroShaftFraction", axonZeroShaftFraction);
        put(b, "enc.mode", encoder.mode.name()); put(b, "enc.ratio", encoder.encoderTurnsPerTurretTurn); put(b, "enc.sign", encoder.sign);
        put(b, "enc.voltsMin", encoder.voltsMin); put(b, "enc.voltsMax", encoder.voltsMax); put(b, "enc.zeroTurns", encoder.zeroTurns); put(b, "enc.countsPerRev", encoder.countsPerRev);
        put(b, "ctl.softMin", control.softMinDeg); put(b, "ctl.softMax", control.softMaxDeg); put(b, "ctl.kP", control.kP); put(b, "ctl.kV", control.kV); put(b, "ctl.kD", control.kD);
        put(b, "ctl.kS", control.kS); put(b, "ctl.neutral", control.neutral); put(b, "ctl.maxPower", control.maxPower); put(b, "ctl.maxVel", control.maxVelDegPerSec);
        put(b, "ctl.maxAccel", control.maxAccelDegPerSec2); put(b, "ctl.brake", control.brakeDegPerSec2);
        put(b, "physicalMin", physicalMinDeg); put(b, "physicalMax", physicalMaxDeg);
        put(b, "directionVerified", directionVerified); put(b, "ratioVerified", ratioVerified); put(b, "limitsVerified", limitsVerified);
        put(b, "neutralCalibrated", neutralCalibrated); put(b, "crossCheckAxon", crossCheckAxon); put(b, "servoReversed", servoReversed);
        return b.toString();
    }

    public static TurretSetup fromText(String text) {
        TurretSetup s = new TurretSetup();
        if (text == null) return s;   // defaults: positional servo, exactly today's robot
        Properties p = new Properties();
        try { p.load(new StringReader(text)); } catch (IOException | IllegalArgumentException e) { s.revision = 0; return s; }
        s.revision = (int) num(p, "revision", 0);
        try { s.backend = Backend.valueOf(p.getProperty("backend", "POSITIONAL_SERVO").trim()); } catch (IllegalArgumentException e) { s.revision = 0; }
        s.servoName = p.getProperty("servoName", s.servoName).trim(); s.axonFeedbackName = p.getProperty("axonFeedbackName", s.axonFeedbackName).trim();
        s.encoderAnalogName = p.getProperty("encoderAnalogName", s.encoderAnalogName).trim(); s.encoderQuadMotorName = p.getProperty("encoderQuadMotorName", s.encoderQuadMotorName).trim();
        s.axon.servoTurnsPerTurretTurn = num(p, "axon.ratio", 2.5); s.axon.voltsAtTurnStart = num(p, "axon.voltsStart", Double.NaN); s.axon.voltsAtTurnEnd = num(p, "axon.voltsEnd", Double.NaN);
        s.axon.sign = (int) num(p, "axon.sign", 1); s.axon.maxShaftTurnsPerSec = num(p, "axon.maxShaftTurnsPerSec", 2.0); s.axon.allowEstimateReference = bool(p, "axon.allowEstimateReference");
        s.axonZeroShaftFraction = num(p, "axon.zeroShaftFraction", Double.NaN);
        try { s.encoder.mode = AbsoluteEncoderFeedback.Mode.valueOf(p.getProperty("enc.mode", "ANALOG_PLUS_QUADRATURE").trim()); } catch (IllegalArgumentException e) { s.revision = 0; }
        s.encoder.encoderTurnsPerTurretTurn = num(p, "enc.ratio", 1.0); s.encoder.sign = (int) num(p, "enc.sign", 1);
        s.encoder.voltsMin = num(p, "enc.voltsMin", 0.0); s.encoder.voltsMax = num(p, "enc.voltsMax", Double.NaN); s.encoder.zeroTurns = num(p, "enc.zeroTurns", Double.NaN);
        s.encoder.countsPerRev = num(p, "enc.countsPerRev", 4096);
        CrTurretController.Config k = s.control;
        k.softMinDeg = num(p, "ctl.softMin", -60); k.softMaxDeg = num(p, "ctl.softMax", 60); k.kP = num(p, "ctl.kP", k.kP); k.kV = num(p, "ctl.kV", k.kV); k.kD = num(p, "ctl.kD", k.kD);
        k.kS = num(p, "ctl.kS", 0); k.neutral = num(p, "ctl.neutral", 0); k.maxPower = num(p, "ctl.maxPower", k.maxPower); k.maxVelDegPerSec = num(p, "ctl.maxVel", k.maxVelDegPerSec);
        k.maxAccelDegPerSec2 = num(p, "ctl.maxAccel", k.maxAccelDegPerSec2); k.brakeDegPerSec2 = num(p, "ctl.brake", k.brakeDegPerSec2);
        s.encoder.travelMinDeg = k.softMinDeg; s.encoder.travelMaxDeg = k.softMaxDeg;
        s.physicalMinDeg = num(p, "physicalMin", Double.NaN); s.physicalMaxDeg = num(p, "physicalMax", Double.NaN);
        s.directionVerified = bool(p, "directionVerified"); s.ratioVerified = bool(p, "ratioVerified"); s.limitsVerified = bool(p, "limitsVerified");
        s.neutralCalibrated = bool(p, "neutralCalibrated"); s.crossCheckAxon = bool(p, "crossCheckAxon"); s.servoReversed = bool(p, "servoReversed");
        return s;
    }

    private static void put(StringBuilder b, String k, Object v) { b.append(k).append('=').append(v).append('\n'); }

    private static boolean bool(Properties p, String k) { return Boolean.parseBoolean(p.getProperty(k, "false").trim()); }

    private static double num(Properties p, String key, double fallback) {
        try { double v = Double.parseDouble(p.getProperty(key, "").trim()); return Double.isNaN(v) ? fallback : v; }
        catch (NumberFormatException e) { return fallback; }
    }

    @Override public String toString() { return String.format(Locale.US, "%s (%s)", backend, usable() ? "ready" : problems().get(0)); }
}
