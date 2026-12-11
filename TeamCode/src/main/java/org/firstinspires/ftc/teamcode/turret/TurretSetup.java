package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.turret.feedback.AbsoluteEncoderFeedback;
import org.firstinspires.ftc.teamcode.turret.feedback.AxonMultiTurnFeedback;
import org.firstinspires.ftc.teamcode.turret.feedback.PairedTurretAngle;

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
    public static final int REVISION = 2;   // 2: Phase 3 (operational limits, quadrature sign, controller terms)
    public static final String FILE = "biobuzz_turret_setup.txt";

    public enum Backend {
        /** Axon in SERVO mode (today's robot): about +-70 deg. Does NOT meet the 250 deg requirement. */
        POSITIONAL_SERVO,
        /** Axon in CR mode, its 4th wire counted over many turns. Needs the centre mark at every INIT. */
        AXON_CR_ANALOG,
        /** Axon in CR mode, AndyMark am-5200 on the turret. Absolute analog and/or quadrature, see encoderMode. */
        AXON_CR_ANDYMARK
    }

    /**
     * Dec 11 2026: the Axon's own 4th-wire port does not work on Ragnar, so the turn-counting backend
     * ({@link Backend#AXON_CR_ANALOG}) reads the HexBore absolute encoder ({@link #HEXBORE}, about 4:1) instead, and the
     * Axon wire is never read. Set false only if a working Axon 4th wire comes back.
     */
    public static final boolean HEXBORE_ONLY = true;
    /** Analog Input name of the HexBore encoder in the robot configuration. */
    public static final String HEXBORE = "turretAbsEncoder";
    /** Name the Axon 4th wire had before {@link #HEXBORE_ONLY}; a file without the name was measured on it. */
    public static final String OLD_AXON_WIRE = "turretFeedback";

    public int revision = REVISION;
    public Backend backend = Backend.POSITIONAL_SERVO;
    /**
     * axonFeedbackName = the analog sensor the turn-counting backend reads. With {@link #HEXBORE_ONLY} it is always
     * the HexBore; a calibration measured on another sensor is thrown away when the file is read (see fromText).
     */
    public String servoName = "pinion", axonFeedbackName = HEXBORE_ONLY ? HEXBORE : OLD_AXON_WIRE, encoderAnalogName = "turretEncoder", encoderQuadMotorName = "turretQuad";
    /**
     * Optional (Setup 4d): the HexBore absolute encoder read NEXT TO the Axon so the turret knows its angle at power-up
     * without the centre mark. Only for the AXON_CR_ANALOG backend. OFF by default.
     */
    public final PairedTurretAngle.Config paired = new PairedTurretAngle.Config();
    /** Analog Input name of the HexBore encoder used for the pairing (a different name from the Axon's). */
    public String pairedEncoderName = HEXBORE;
    public final AxonMultiTurnFeedback.Config axon = new AxonMultiTurnFeedback.Config();
    public final AbsoluteEncoderFeedback.Config encoder = new AbsoluteEncoderFeedback.Config();
    public final CrTurretController.Config control = new CrTurretController.Config();
    /** Axon single-turn reading with the turret on its centre mark (for the optional estimate reference). */
    public double axonZeroShaftFraction = Double.NaN;
    /** Measured hard stops / cable limits, deg. Soft limits are kept inside these by {@link #LIMIT_MARGIN_DEG}. */
    public double physicalMinDeg = Double.NaN, physicalMaxDeg = Double.NaN;
    /**
     * OPERATIONAL limits: the most the match code will ever use, deg. The goal is +-120 (240 deg usable), which needs
     * a measured SAFE physical range of +-128 with the 8 deg margin. Kept separate from the physical limits: the
     * effective range is the smaller of the two, never widened by software.
     */
    public double operationalMinDeg = -120, operationalMaxDeg = 120;
    /** Free text the team writes in Setup 4b for the turret hardware (gears, servo, encoder). See HardwareRevisions. */
    public String hardwareRevision = "";
    /** Keys that held a value that is not a number (the file is then not used). */
    public final List<String> malformed = new ArrayList<String>();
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
        if (revision != REVISION) { p.add("turret setup revision " + revision + " is not " + REVISION + ": run Setup 4b"); return p; }
        if (!malformed.isEmpty()) { p.add("turret setup file has bad values for " + malformed + ": run Setup 4b"); return p; }
        if (!(operationalMinDeg < 0 && operationalMaxDeg > 0 && operationalMaxDeg - operationalMinDeg < 300)) p.add("operational limits must straddle 0 and stay under 300 deg apart");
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
        k.softMinDeg = Math.max(k.softMinDeg, operationalMinDeg);
        k.softMaxDeg = Math.min(k.softMaxDeg, operationalMaxDeg);
        // Battery on the turret: never past the hard cap, whatever was measured or saved.
        k.softMinDeg = Math.max(k.softMinDeg, -TurretCap.deg());
        k.softMaxDeg = Math.min(k.softMaxDeg, TurretCap.deg());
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
        k.kA = s.kA; k.kI = s.kI; k.iLimit = s.iLimit; k.kSLeft = s.kSLeft; k.kSRight = s.kSRight; k.holdGainScale = s.holdGainScale;
        k.stopMarginDeg = s.stopMarginDeg; k.maxBrakePower = s.maxBrakePower;
        return k;
    }

    /**
     * The pairing settings with the Axon values (ratio, direction, centre reading) and the search range filled in from
     * this setup, so the two can never drift apart. Search = the widest of the operational and measured physical
     * limits, plus 15 deg each side (an out-of-travel start is still found, not mistaken).
     */
    public PairedTurretAngle.Config pairedConfig() {
        PairedTurretAngle.Config c = paired;
        c.axonRatio = axon.servoTurnsPerTurretTurn;
        c.axonSign = axon.sign;
        c.axonZero = axonZeroShaftFraction;
        double lo = operationalMinDeg, hi = operationalMaxDeg;
        if (Double.isFinite(physicalMinDeg)) lo = Math.min(lo, physicalMinDeg);
        if (Double.isFinite(physicalMaxDeg)) hi = Math.max(hi, physicalMaxDeg);
        c.searchMinDeg = lo - 15;
        c.searchMaxDeg = hi + 15;
        return c;
    }

    /** The pairing is switched on, for a backend that can use it. */
    public boolean pairingOn() { return paired.enabled && backend == Backend.AXON_CR_ANALOG && !countsOnPairedEncoder(); }

    /** The turn-counting sensor IS the HexBore: there is nothing to pair it with (Setup 4d is not used). */
    public boolean countsOnPairedEncoder() { return axonFeedbackName.equals(pairedEncoderName); }

    /**
     * Point the turn-counting backend at the HexBore. Everything measured on the old sensor (band, direction, centre,
     * ratio) no longer applies and must be measured again in Setup 4b; the servo's neutral/friction and the limits in
     * degrees still hold. Pairing and the Axon cross-check are switched off (they would read the same sensor twice).
     *
     * @return true if anything was reset
     */
    public boolean useHexBoreFeedback() {
        if (axonFeedbackName.equals(HEXBORE) && pairedEncoderName.equals(HEXBORE)) return false;
        resetToHexBore();
        return true;
    }

    private void resetToHexBore() {
        axonFeedbackName = HEXBORE;
        pairedEncoderName = HEXBORE;
        axon.voltsAtTurnStart = Double.NaN; axon.voltsAtTurnEnd = Double.NaN; axon.sign = 1;
        axonZeroShaftFraction = Double.NaN;
        directionVerified = false; ratioVerified = false;
        paired.enabled = false; paired.verified = false;
        crossCheckAxon = false;
    }

    /** "-45..+45 deg (limits NOT measured)" - what the match code really uses. */
    public String travelDescribe() {
        if (!continuous()) return "positional servo travel (Setup 4, about +-70 deg) | cap " + TurretCap.describe();
        CrTurretController.Config k = effectiveControl();
        return String.format(Locale.US, "%.0f..%+.0f deg%s | cap %s", k.softMinDeg, k.softMaxDeg, limitsVerified ? "" : " (limits NOT measured: conservative)", TurretCap.describe());
    }

    public String describe() {
        switch (backend) {
            case POSITIONAL_SERVO: return "positional Axon (servo mode): about +-70 deg, does NOT reach 250 deg";
            case AXON_CR_ANALOG: return countsOnPairedEncoder() ? "Axon CR + HexBore \"" + axonFeedbackName + "\" (counts turns, centre mark at INIT)"
                    : "Axon CR + 4th wire (multi-turn, centre mark at INIT)";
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
        put(b, "opMin", operationalMinDeg); put(b, "opMax", operationalMaxDeg); put(b, "hardwareRevision", hardwareRevision);
        put(b, "enc.quadSign", encoder.quadSign); put(b, "axon.uncertainty", axon.uncertaintyDeg);
        put(b, "ctl.kA", control.kA); put(b, "ctl.kI", control.kI); put(b, "ctl.iLimit", control.iLimit); put(b, "ctl.kSLeft", control.kSLeft); put(b, "ctl.kSRight", control.kSRight);
        put(b, "ctl.holdGainScale", control.holdGainScale); put(b, "ctl.holdBand", control.holdBandDeg); put(b, "ctl.stallPower", control.stallPower);
        put(b, "ctl.stopMargin", control.stopMarginDeg); put(b, "ctl.maxBrakePower", control.maxBrakePower);
        put(b, "pair.enabled", paired.enabled); put(b, "pair.verified", paired.verified); put(b, "pair.encoderName", pairedEncoderName);
        put(b, "pair.encRatio", paired.encRatio); put(b, "pair.encSign", paired.encSign); put(b, "pair.voltsMin", paired.encVoltsMin);
        put(b, "pair.voltsMax", paired.encVoltsMax); put(b, "pair.encZero", paired.encZero); put(b, "pair.agreeDeg", paired.agreeDeg);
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
        s.operationalMinDeg = num(p, "opMin", -120); s.operationalMaxDeg = num(p, "opMax", 120);
        s.hardwareRevision = p.getProperty("hardwareRevision", "").trim();
        s.encoder.quadSign = (int) num(p, "enc.quadSign", 0); s.axon.uncertaintyDeg = num(p, "axon.uncertainty", 1.0);
        k.kA = num(p, "ctl.kA", 0); k.kI = num(p, "ctl.kI", 0); k.iLimit = num(p, "ctl.iLimit", k.iLimit);
        k.kSLeft = num(p, "ctl.kSLeft", Double.NaN); k.kSRight = num(p, "ctl.kSRight", Double.NaN);
        k.holdGainScale = num(p, "ctl.holdGainScale", k.holdGainScale); k.holdBandDeg = num(p, "ctl.holdBand", k.holdBandDeg);
        k.stallPower = num(p, "ctl.stallPower", k.stallPower); k.stopMarginDeg = num(p, "ctl.stopMargin", k.stopMarginDeg);
        k.maxBrakePower = num(p, "ctl.maxBrakePower", k.maxBrakePower);
        s.paired.enabled = bool(p, "pair.enabled"); s.paired.verified = bool(p, "pair.verified");
        s.pairedEncoderName = p.getProperty("pair.encoderName", s.pairedEncoderName).trim();
        s.paired.encRatio = num(p, "pair.encRatio", 4.0); s.paired.encSign = (int) num(p, "pair.encSign", 0);
        s.paired.encVoltsMin = num(p, "pair.voltsMin", 0.0); s.paired.encVoltsMax = num(p, "pair.voltsMax", Double.NaN);
        s.paired.encZero = num(p, "pair.encZero", Double.NaN); s.paired.agreeDeg = num(p, "pair.agreeDeg", 4);
        // A calibration measured on the Axon 4th wire (or a file from before the name was saved) is not used for the
        // HexBore: reset it so Setup 4b measures the HexBore. The Axon wire is never read.
        if (HEXBORE_ONLY && !(p.getProperty("axonFeedbackName", OLD_AXON_WIRE).trim().equals(HEXBORE)
                && p.getProperty("pair.encoderName", HEXBORE).trim().equals(HEXBORE))) s.resetToHexBore();
        for (String key : p.stringPropertyNames()) {
            String v = p.getProperty(key).trim();
            if (NUMERIC.contains("," + key + ",") && !v.isEmpty() && !v.equals("NaN")) {
                try { if (Double.isInfinite(Double.parseDouble(v))) s.malformed.add(key); } catch (NumberFormatException e) { s.malformed.add(key); }
            }
        }
        return s;
    }

    private static final String NUMERIC = ",revision,axon.ratio,axon.voltsStart,axon.voltsEnd,axon.sign,axon.maxShaftTurnsPerSec,axon.zeroShaftFraction,"
            + "enc.ratio,enc.sign,enc.quadSign,enc.voltsMin,enc.voltsMax,enc.zeroTurns,enc.countsPerRev,ctl.softMin,ctl.softMax,ctl.kP,ctl.kV,ctl.kD,ctl.kS,"
            + "ctl.neutral,ctl.maxPower,ctl.maxVel,ctl.maxAccel,ctl.brake,physicalMin,physicalMax,opMin,opMax,ctl.kA,ctl.kI,ctl.iLimit,ctl.kSLeft,ctl.kSRight,"
            + "ctl.holdGainScale,ctl.holdBand,ctl.stallPower,ctl.stopMargin,ctl.maxBrakePower,axon.uncertainty,"
            + "pair.encRatio,pair.encSign,pair.voltsMin,pair.voltsMax,pair.encZero,pair.agreeDeg,";

    private static void put(StringBuilder b, String k, Object v) { b.append(k).append('=').append(v).append('\n'); }

    private static boolean bool(Properties p, String k) { return Boolean.parseBoolean(p.getProperty(k, "false").trim()); }

    private static double num(Properties p, String key, double fallback) {
        try { double v = Double.parseDouble(p.getProperty(key, "").trim()); return Double.isNaN(v) ? fallback : v; }
        catch (NumberFormatException e) { return fallback; }
    }

    @Override public String toString() { return String.format(Locale.US, "%s (%s)", backend, usable() ? "ready" : problems().get(0)); }
}
