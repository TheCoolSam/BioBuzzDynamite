package org.firstinspires.ftc.teamcode.turret.feedback;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Backend B: the Axon MAX MK2's own 4th-wire analog feedback, servo in CONTINUOUS ROTATION mode, through the
 * 2.5:1 pinion. Pure logic: give it each voltage reading and the time it was read.
 *
 * <p><b>Why it needs a centre mark.</b> The feedback repeats every servo turn, which is every 360 / 2.5 = 144 deg of
 * turret. One reading cannot tell 0 deg from +144 or -144 deg. So the angle is only {@link TurretMeasurement#referenced}
 * after the driver confirms "turret is on its centre mark" ({@link #referenceAt}). From then on whole servo turns
 * are counted.
 *
 * <p><b>Counting is only trusted while it cannot be wrong.</b> Between two readings the shaft must move less than
 * half a turn, or the direction of the wrap is ambiguous. Each step is checked against the measured time since the
 * last reading and the fastest the servo can turn ({@link Config#maxShaftTurnsPerSec}). A step that is impossible,
 * or a gap long enough that the shaft COULD have turned half a turn, latches a fault: the angle is then unknown
 * (not "probably the same") and stays unknown until the turret is re-centred and confirmed again. Nothing ever
 * silently continues from a corrupted count.
 *
 * <p>Optional reference from an estimate (Limelight + Pinpoint): {@link #referenceFromEstimate} accepts an outside
 * turret-angle estimate only if exactly one of the 144-deg candidates is within the tolerance and every other
 * candidate is far away. It is OFF unless {@link Config#allowEstimateReference} is set after it has been shown to
 * work (Setup 4 repeatability page).
 */
public final class AxonMultiTurnFeedback {
    public static final class Config {
        /** Servo shaft turns per turret turn (80T pinion on 200T ring: 2.5). */
        public double servoTurnsPerTurretTurn = 2.5;
        /** Measured with a full-turn sweep in Setup 4: the voltage at the two ends of one shaft turn. */
        public double voltsAtTurnStart = Double.NaN, voltsAtTurnEnd = Double.NaN;
        /** +1 if the voltage rises when the turret turns LEFT, -1 if it falls (measured in Setup 4). */
        public int sign = 1;
        /**
         * Fastest the shaft can turn, plus margin, for a sensor geared {@link #REFERENCE_RATIO}:1 (the Axon). Used for the
         * impossible-step and gap checks. A sensor geared faster (the HexBore, about 4:1) turns faster for the same
         * turret speed, so the limit is scaled by the measured ratio: see {@link #maxSensorTurnsPerSec()}.
         */
        public double maxShaftTurnsPerSec = 2.0;
        public static final double REFERENCE_RATIO = 2.5;

        /** The step/gap limit actually used: the same TURRET speed whatever the gearing (never below the saved value). */
        public double maxSensorTurnsPerSec() { return maxShaftTurnsPerSec * Math.max(1, servoTurnsPerTurretTurn / REFERENCE_RATIO); }
        /** Readings this far outside the calibrated band are not a feedback signal (unplugged, shorted). */
        public double outsideBandVolts = 0.08;
        /** Off until Setup 4 has shown it picks the right candidate every time. */
        public boolean allowEstimateReference = false;
        public double estimateToleranceDeg = 20;
        /** Angle uncertainty reported with each reading, deg (ADC step + backlash). Setup 4c measures repeatability. */
        public double uncertaintyDeg = 1.0;

        public List<String> problems() {
            List<String> p = new ArrayList<String>();
            if (!(servoTurnsPerTurretTurn >= 1)) p.add("gear ratio not set");
            if (!(Double.isFinite(voltsAtTurnStart) && Double.isFinite(voltsAtTurnEnd) && Math.abs(voltsAtTurnEnd - voltsAtTurnStart) > 0.5))
                p.add("feedback voltage band not measured (Setup 4, sweep)");
            if (sign != 1 && sign != -1) p.add("direction not set");
            if (!(maxShaftTurnsPerSec > 0)) p.add("max shaft speed not set");
            return p;
        }
    }

    private final Config c;
    private final AngleFilter filter = new AngleFilter(0.04);
    private double previousShaft = Double.NaN, shaftTurns, lastSec = Double.NaN, rawRateTurnsPerSec;
    private double referenceShaftTurns = Double.NaN, referenceAngleDeg;
    private String fault = "";

    public AxonMultiTurnFeedback(Config c) {
        this.c = c;
        if (!c.problems().isEmpty()) fault = "NOT CALIBRATED: " + c.problems().get(0);
    }

    /** Single-turn shaft position 0..1 from a voltage, or NaN if outside the calibrated band. */
    public double shaftFraction(double volts) {
        double lo = Math.min(c.voltsAtTurnStart, c.voltsAtTurnEnd), hi = Math.max(c.voltsAtTurnStart, c.voltsAtTurnEnd);
        if (!Double.isFinite(volts) || volts < lo - c.outsideBandVolts || volts > hi + c.outsideBandVolts) return Double.NaN;
        double f = (volts - c.voltsAtTurnStart) / (c.voltsAtTurnEnd - c.voltsAtTurnStart);
        return f - Math.floor(f);
    }

    /** One reading. Returns the measurement for this loop. */
    public TurretMeasurement update(double volts, double nowSec) {
        if (!c.problems().isEmpty()) return TurretMeasurement.invalid(TurretMeasurement.Source.AXON_CR_ANALOG, nowSec, false, fault);
        double shaft = shaftFraction(volts);
        if (Double.isNaN(shaft)) return lose(nowSec, String.format(Locale.US, "FEEDBACK OUT OF BAND (%.2f V): wire? RE-CENTRE + CONFIRM", volts));
        boolean counting = Double.isFinite(referenceShaftTurns);
        if (Double.isFinite(previousShaft) && Double.isFinite(lastSec) && !counting) {
            // Not referenced yet (or after a fault): nothing to protect, just follow the reading.
            double step = shaft - previousShaft;
            step -= Math.floor(step + 0.5);
            shaftTurns += step;
            trackRate(step, nowSec - lastSec);
        } else if (Double.isFinite(previousShaft) && Double.isFinite(lastSec)) {
            double dt = nowSec - lastSec;
            // The longest gap after which the wrap direction is still certain.
            if (dt * c.maxSensorTurnsPerSec() >= 0.45) return lose(nowSec, String.format(Locale.US, "FEEDBACK GAP %.0f ms: turns may be miscounted. RE-CENTRE + CONFIRM", dt * 1000));
            double step = shaft - previousShaft;
            step -= Math.floor(step + 0.5);
            if (Math.abs(step) > c.maxSensorTurnsPerSec() * Math.max(dt, 0.005) + 0.03)
                return lose(nowSec, String.format(Locale.US, "IMPOSSIBLE FEEDBACK STEP (%.2f turn in %.0f ms). RE-CENTRE + CONFIRM", step, dt * 1000));
            shaftTurns += step;
            trackRate(step, dt);
        } else if (Double.isNaN(previousShaft)) shaftTurns = 0;
        previousShaft = shaft;
        lastSec = nowSec;
        if (!fault.isEmpty()) return TurretMeasurement.invalid(TurretMeasurement.Source.AXON_CR_ANALOG, nowSec, false, fault);
        if (Double.isNaN(referenceShaftTurns)) {
            return TurretMeasurement.invalid(TurretMeasurement.Source.AXON_CR_ANALOG, nowSec, false, "NOT REFERENCED: turret on centre mark, then confirm");
        }
        double angle = angleFromTurns(shaftTurns);
        return new TurretMeasurement(TurretMeasurement.Source.AXON_CR_ANALOG, angle, filter.update(angle, nowSec), nowSec, true, true, "", c.uncertaintyDeg);
    }

    private void trackRate(double step, double dt) {
        if (!(dt > 1e-4)) return;
        double a = Math.min(1, dt / 0.08);
        rawRateTurnsPerSec += a * (step / dt - rawRateTurnsPerSec);
    }

    /**
     * Turret speed from the raw shaft reading, deg/s, available BEFORE a reference (used to refuse a centre confirm
     * while the turret is moving). NaN without readings.
     */
    public double rawTurretRateDegPerSec() {
        if (Double.isNaN(previousShaft) || !(c.servoTurnsPerTurretTurn > 0)) return Double.NaN;
        return c.sign * rawRateTurnsPerSec / c.servoTurnsPerTurretTurn * 360;
    }

    private double angleFromTurns(double turns) {
        return referenceAngleDeg + c.sign * (turns - referenceShaftTurns) / c.servoTurnsPerTurretTurn * 360;
    }

    private TurretMeasurement lose(double nowSec, String why) {
        fault = why;
        referenceShaftTurns = Double.NaN;   // the count can no longer be trusted
        previousShaft = Double.NaN;
        rawRateTurnsPerSec = 0;
        lastSec = nowSec;
        filter.reset();
        return TurretMeasurement.invalid(TurretMeasurement.Source.AXON_CR_ANALOG, nowSec, false, why);
    }

    /**
     * The driver confirms the turret is at this angle now (normally 0 = on the centre mark). Needs one good reading
     * first. Clears a latched fault.
     */
    public boolean referenceAt(double angleDeg) {
        if (!c.problems().isEmpty() || Double.isNaN(previousShaft)) return false;
        referenceShaftTurns = shaftTurns;
        referenceAngleDeg = angleDeg;
        fault = "";
        filter.reset();
        return true;
    }

    /** Turret angles that the current single-turn reading could mean, inside [minDeg, maxDeg]. */
    public List<Double> candidates(double minDeg, double maxDeg, double zeroShaftFraction) {
        List<Double> out = new ArrayList<Double>();
        if (Double.isNaN(previousShaft)) return out;
        double period = 360 / c.servoTurnsPerTurretTurn;
        double frac = previousShaft - zeroShaftFraction;
        frac -= Math.floor(frac + 0.5);
        double base = c.sign * frac * period;
        for (int k = -4; k <= 4; k++) { double a = base + k * period; if (a >= minDeg && a <= maxDeg) out.add(a); }
        return out;
    }

    /**
     * Optional reference from an outside estimate. Only when enabled, only if exactly one candidate is within the
     * tolerance and the next nearest is more than twice the tolerance away.
     *
     * @param zeroShaftFraction single-turn reading recorded with the turret on its centre mark (Setup 4)
     * @return "" on success, else why not
     */
    public String referenceFromEstimate(double estimateDeg, double minDeg, double maxDeg, double zeroShaftFraction) {
        if (!c.allowEstimateReference) return "estimate reference is off (not yet shown to be reliable)";
        if (!Double.isFinite(estimateDeg)) return "no estimate";
        List<Double> cand = candidates(minDeg, maxDeg, zeroShaftFraction);
        double best = Double.NaN, second = Double.POSITIVE_INFINITY;
        for (double a : cand) {
            double e = Math.abs(a - estimateDeg);
            if (Double.isNaN(best) || e < Math.abs(best - estimateDeg)) { if (Double.isFinite(best)) second = Math.min(second, Math.abs(best - estimateDeg)); best = a; }
            else second = Math.min(second, e);
        }
        if (Double.isNaN(best) || Math.abs(best - estimateDeg) > c.estimateToleranceDeg) return "no candidate near the estimate";
        if (second < 2 * c.estimateToleranceDeg) return "ambiguous: two candidates near the estimate";
        return referenceAt(best) ? "" : "no reading yet";
    }

    public String fault() { return fault; }

    public boolean referenced() { return Double.isFinite(referenceShaftTurns) && fault.isEmpty(); }

    /** Servo turns counted since the first reading (for Setup 4). */
    public double shaftTurns() { return shaftTurns; }

    /** Last single-turn reading 0..1, NaN if none. */
    public double lastShaftFraction() { return previousShaft; }
}
