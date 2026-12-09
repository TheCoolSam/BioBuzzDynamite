package org.firstinspires.ftc.teamcode.turret.feedback;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Backend A: AndyMark HexBore Absolute Encoder (am-5200) on the turret. Pure logic.
 *
 * <p>What the encoder offers (AndyMark spec page, checked Dec 7 2026): quadrature A/B (incremental, 4096 counts per
 * revolution), absolute PWM (12-bit) and absolute ANALOG (0 to about 1 V over one revolution). It runs on 3.3-16 V
 * with 3.3 V logic. The REV hubs cannot read a PWM input, so this code uses the two interfaces the FTC SDK really
 * reads: the ANALOG output on an analog port (absolute) and the quadrature on a motor port's encoder input
 * (incremental). Either one alone, or both.
 *
 * <ul>
 *   <li><b>Analog only</b>: absolute. Valid as soon as it reads, IF one encoder turn covers the whole turret travel
 *       ({@link Config#absoluteIsUnique}). Resolution is the hub ADC's (about 0.3 deg per step at 1 V full scale).</li>
 *   <li><b>Quadrature only</b>: incremental. Precise, but NOT absolute: needs the centre mark like the Axon.</li>
 *   <li><b>Both</b> (preferred): the analog gives the absolute start, the quadrature gives the fine angle, and the two
 *       are compared every loop. A disagreement is a fault, never a silent correction.</li>
 * </ul>
 *
 * <p>Mount it so its wrap point (0 V / 1 V jump) falls in the turret's REAR region, which the turret never enters:
 * then a disconnected wire (0 V) reads as "outside the travel", which is caught.
 */
public final class AbsoluteEncoderFeedback {
    public enum Mode { ANALOG, QUADRATURE, ANALOG_PLUS_QUADRATURE }

    public static final class Config {
        public Mode mode = Mode.ANALOG_PLUS_QUADRATURE;
        /** Encoder turns per turret turn (1.0 if it sits on the turret ring axis). Measured in Setup 4. */
        public double encoderTurnsPerTurretTurn = 1.0;
        /** +1 if the ANALOG reading rises when the turret turns LEFT. Verified in Setup 4b. */
        public int sign = 1;
        /**
         * +1 if the QUADRATURE count rises when the turret turns LEFT. Calibrated separately from the analog sign
         * (they are different signals and can be wired either way). 0 = not verified.
         */
        public int quadSign = 0;
        /** Readings outside [voltsMin - this, voltsMax + this] are not an encoder signal (unplugged, shorted). */
        public double electricalMarginVolts = 0.05;
        /** Uncertainty reported with the angle, deg (analog alone is coarser than quadrature). */
        public double analogUncertaintyDeg = 1.0, quadUncertaintyDeg = 0.5;
        /** Analog volts at the bottom and top of one encoder turn (spec: 0 to about 1 V; measure it). */
        public double voltsMin = 0.0, voltsMax = Double.NaN;
        /** Encoder single-turn reading (0..1) with the turret on its centre mark. Setup 4. */
        public double zeroTurns = Double.NaN;
        /** Quadrature counts per encoder revolution (spec: 4096). */
        public double countsPerRev = 4096;
        /** Turret travel the absolute reading must cover without wrapping. */
        public double travelMinDeg = -125, travelMaxDeg = 125, outsideMarginDeg = 15;
        public double maxTurretDegPerSec = 900, staleSec = 0.25;
        /** Analog and quadrature may differ this much (analog noise + backlash) before it is a fault. */
        public double disagreeDeg = 4, disagreeSec = 0.25;
        /** Good readings in a row before a faulted absolute reading is trusted again. */
        public int recoverReadings = 5;

        public boolean usesAnalog() { return mode != Mode.QUADRATURE; }
        public boolean usesQuadrature() { return mode != Mode.ANALOG; }

        /** One encoder turn covers the whole travel, so the analog angle is absolute. */
        public boolean absoluteIsUnique() {
            return encoderTurnsPerTurretTurn > 0 && (travelMaxDeg - travelMinDeg + 2 * outsideMarginDeg) * encoderTurnsPerTurretTurn < 360;
        }

        public List<String> problems() {
            List<String> p = new ArrayList<String>();
            if (!(encoderTurnsPerTurretTurn > 0)) p.add("encoder-to-turret ratio not set");
            if (sign != 1 && sign != -1) p.add("direction not verified");
            if (usesAnalog()) {
                if (!(Double.isFinite(voltsMin) && Double.isFinite(voltsMax) && voltsMax - voltsMin > 0.3)) p.add("analog band not measured");
                if (!Double.isFinite(zeroTurns)) p.add("centre reading not recorded");
                if (mode == Mode.ANALOG && !absoluteIsUnique()) p.add("one encoder turn does not cover the travel: analog alone is not absolute here");
            }
            if (usesQuadrature() && !(countsPerRev > 0)) p.add("counts per rev not set");
            if (usesQuadrature() && quadSign != 1 && quadSign != -1) p.add("quadrature direction not verified (Setup 4b, separately from the analog)");
            return p;
        }
    }

    private final Config c;
    private final AngleFilter filter = new AngleFilter(0.03);
    private TurretMeasurement.Source source;
    private double quadRefCounts = Double.NaN, quadRefAngle, lastAngle = Double.NaN, lastSec = Double.NaN, disagreeSince = Double.NaN;
    private int good, absStreak;
    private String fault = "";
    private boolean latched;

    public AbsoluteEncoderFeedback(Config c) {
        this.c = c;
        source = c.mode == Mode.ANALOG ? TurretMeasurement.Source.ANDYMARK_ABSOLUTE
                : c.mode == Mode.QUADRATURE ? TurretMeasurement.Source.ANDYMARK_QUADRATURE : TurretMeasurement.Source.ANDYMARK_ABSOLUTE_PLUS_QUADRATURE;
        if (!c.problems().isEmpty()) { fault = "NOT CALIBRATED: " + c.problems().get(0); latched = true; }
    }

    /** Absolute turret angle from the analog voltage, NaN if outside the allowed travel or not absolute here. */
    public double analogAngle(double volts) {
        if (!Double.isFinite(volts) || !c.absoluteIsUnique()) return Double.NaN;
        // Electrical plausibility BEFORE the wrap: an unplugged (0 V) or shorted wire must not wrap into a legal angle.
        if (!electricallyValid(volts)) return Double.NaN;
        double turns = (volts - c.voltsMin) / (c.voltsMax - c.voltsMin);
        double rel = turns - c.zeroTurns;
        rel -= Math.floor(rel + 0.5);
        double a = c.sign * rel * 360 / c.encoderTurnsPerTurretTurn;
        if (a < c.travelMinDeg - c.outsideMarginDeg || a > c.travelMaxDeg + c.outsideMarginDeg) return Double.NaN;
        return a;
    }

    /** The voltage is inside the measured output band (plus a small margin). */
    public boolean electricallyValid(double volts) {
        return Double.isFinite(volts) && Double.isFinite(c.voltsMin) && Double.isFinite(c.voltsMax)
                && volts >= c.voltsMin - c.electricalMarginVolts && volts <= c.voltsMax + c.electricalMarginVolts;
    }

    /**
     * One loop.
     *
     * @param volts  analog reading (NaN if not used / not read)
     * @param counts quadrature position, counts (NaN if not used / not read)
     */
    public TurretMeasurement update(double volts, double counts, double nowSec) {
        if (!c.problems().isEmpty()) return TurretMeasurement.invalid(source, nowSec, false, fault);
        double abs = c.usesAnalog() ? analogAngle(volts) : Double.NaN;
        if (c.usesAnalog() && c.absoluteIsUnique() && Double.isNaN(abs))
            return bad(nowSec, electricallyValid(volts)
                    ? String.format(Locale.US, "ANALOG ANGLE OUTSIDE TRAVEL (%.2f V): mounting or rear sector?", volts)
                    : String.format(Locale.US, "ANALOG VOLTAGE INVALID (%.2f V): wire unplugged or shorted?", volts), false);
        if (c.usesQuadrature() && !Double.isFinite(counts)) return bad(nowSec, "NO QUADRATURE READING", true);

        // Quadrature reference: from the absolute analog when available, else the centre mark.
        absStreak = Double.isFinite(abs) ? absStreak + 1 : 0;
        if (c.usesQuadrature() && Double.isNaN(quadRefCounts) && Double.isFinite(abs) && absStreak >= c.recoverReadings) {
            quadRefCounts = counts;
            quadRefAngle = abs;
        }
        double quad = c.usesQuadrature() && Double.isFinite(quadRefCounts)
                ? quadRefAngle + c.quadSign * (counts - quadRefCounts) / c.countsPerRev * 360 / c.encoderTurnsPerTurretTurn : Double.NaN;
        double angle = c.usesQuadrature() ? quad : abs;

        // Plausibility and staleness, on measured time.
        if (Double.isFinite(lastSec) && nowSec - lastSec > c.staleSec) {
            boolean incrementalOnly = c.mode == Mode.QUADRATURE || !c.absoluteIsUnique();
            return bad(nowSec, String.format(Locale.US, "STALE FEEDBACK (%.0f ms)", (nowSec - lastSec) * 1000), incrementalOnly);
        }
        if (Double.isFinite(angle) && Double.isFinite(lastAngle) && Double.isFinite(lastSec)) {
            double dt = Math.max(1e-3, nowSec - lastSec);
            if (Math.abs(angle - lastAngle) > c.maxTurretDegPerSec * dt + 3)
                return bad(nowSec, String.format(Locale.US, "IMPOSSIBLE JUMP %.0f deg", angle - lastAngle), c.mode == Mode.QUADRATURE);
        }
        // Both sensors: compare.
        if (c.mode == Mode.ANALOG_PLUS_QUADRATURE && Double.isFinite(abs) && Double.isFinite(quad)) {
            if (Math.abs(abs - quad) > c.disagreeDeg) {
                if (Double.isNaN(disagreeSince)) disagreeSince = nowSec;
                if (nowSec - disagreeSince >= c.disagreeSec) {
                    quadRefCounts = Double.NaN;   // re-take the reference from the absolute once it is healthy again
                    return bad(nowSec, String.format(Locale.US, "ENCODERS DISAGREE: analog %.1f vs quadrature %.1f deg", abs, quad), false);
                }
            } else disagreeSince = Double.NaN;
        }
        lastSec = nowSec;
        if (!Double.isFinite(angle)) {
            return TurretMeasurement.invalid(source, nowSec, false, c.mode == Mode.QUADRATURE ? "NOT REFERENCED: turret on centre mark, then confirm" : "waiting for steady readings");
        }
        lastAngle = angle;
        if (latched) {
            if (c.mode == Mode.QUADRATURE) return TurretMeasurement.invalid(source, nowSec, false, fault);
            if (++good < c.recoverReadings) return TurretMeasurement.invalid(source, nowSec, true, fault + " (recovering " + good + "/" + c.recoverReadings + ")");
            latched = false;
            fault = "";
        }
        good++;
        return new TurretMeasurement(source, angle, filter.update(angle, nowSec), nowSec, true, true, "",
                c.usesQuadrature() ? c.quadUncertaintyDeg : c.analogUncertaintyDeg);
    }

    private TurretMeasurement bad(double nowSec, String why, boolean needsReference) {
        fault = why;
        latched = true;
        good = 0;
        absStreak = 0;
        lastAngle = Double.NaN;
        filter.reset();
        if (needsReference) quadRefCounts = Double.NaN;
        lastSec = nowSec;
        return TurretMeasurement.invalid(source, nowSec, !needsReference, why);
    }

    /**
     * QUADRATURE-ONLY mode: the driver confirms the turret is at this angle (centre mark = 0). Refused in the analog
     * modes: there the absolute reading is the reference, and a hand confirm must never overwrite (zero) it.
     */
    public boolean referenceAt(double angleDeg, double counts) {
        if (c.mode != Mode.QUADRATURE || !Double.isFinite(counts)) return false;
        quadRefCounts = counts;
        quadRefAngle = angleDeg;
        latched = false;
        fault = "";
        good = c.recoverReadings;
        lastAngle = Double.NaN;
        filter.reset();
        return true;
    }

    public String fault() { return fault; }
}
