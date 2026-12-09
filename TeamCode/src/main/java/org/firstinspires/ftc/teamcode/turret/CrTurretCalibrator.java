package org.firstinspires.ftc.teamcode.turret;

import java.util.List;
import java.util.Locale;

/**
 * The measuring parts of Setup 4b (CR turret), without the SDK so they can be tested. Every number it produces is a
 * MEASUREMENT on the robot; nothing here supplies a default that would be saved as if it were measured.
 */
public final class CrTurretCalibrator {
    private CrTurretCalibrator() { }

    /** Single-turn position 0..1 from a voltage inside a measured band, NaN outside it. */
    public static double fraction(double volts, double lo, double hi) {
        if (!Double.isFinite(volts) || !(hi - lo > 0.05)) return Double.NaN;
        double f = (volts - lo) / (hi - lo);
        return f - Math.floor(f);
    }

    /** Counts whole turns of a single-turn signal (the shortest step between readings is taken). */
    public static final class Unwrap {
        private double last = Double.NaN, turns;

        public double update(double fraction) {
            if (!Double.isFinite(fraction)) return turns;
            if (Double.isNaN(last)) { last = fraction; turns = fraction; return turns; }
            double step = fraction - last;
            step -= Math.floor(step + 0.5);
            turns += step;
            last = fraction;
            return turns;
        }

        public double turns() { return turns; }
        public void reset() { last = Double.NaN; turns = 0; }
    }

    /** Lowest and highest voltage seen during a full-turn sweep: the feedback band. */
    public static final class Band {
        public double lo = Double.POSITIVE_INFINITY, hi = Double.NEGATIVE_INFINITY;
        private int wraps;
        private double last = Double.NaN;

        public void add(double volts) {
            if (!Double.isFinite(volts)) return;
            if (Double.isFinite(last) && Math.abs(volts - last) > 0.5 * Math.max(0.2, hi - lo)) wraps++;
            lo = Math.min(lo, volts); hi = Math.max(hi, volts);
            last = volts;
        }

        /** A wrap (sudden jump from one end to the other) has been seen: the band covers a whole turn. */
        public boolean complete() { return wraps >= 1 && hi - lo > 0.3; }

        public String describe() {
            return lo > hi ? "no readings" : String.format(Locale.US, "%.3f..%.3f V, %d wrap(s)%s", lo, hi, wraps, complete() ? "" : ": keep turning");
        }
    }

    /**
     * Finds the CR power that only just starts the turret moving, each way. Ramps the power slowly from 0 until the
     * measured position has moved {@code moveTurns} of the sensor, then records it.
     */
    public static final class Breakaway {
        private final double rampPerSec, moveTurns, maxPower;
        private int dir = 1;
        private double power, startTurns = Double.NaN, restSec;
        public double plus = Double.NaN, minus = Double.NaN;
        public String status = "ready";

        public Breakaway(double rampPerSec, double moveTurns, double maxPower) {
            this.rampPerSec = rampPerSec; this.moveTurns = moveTurns; this.maxPower = maxPower;
        }

        /** @return power to command this loop (0 when finished) */
        public double update(double sensorTurns, double dt) {
            if (done()) { status = "done"; return 0; }
            if (restSec > 0) { restSec -= dt; startTurns = Double.NaN; power = 0; status = "settling"; return 0; }
            if (Double.isNaN(startTurns)) startTurns = sensorTurns;
            if (Math.abs(sensorTurns - startTurns) >= moveTurns) {
                if (dir > 0) plus = power; else minus = -power;
                dir = -dir; power = 0; restSec = 0.5;
                status = "moved";
                return 0;
            }
            power += rampPerSec * dt;
            if (power > maxPower) { status = "NO MOVEMENT up to " + maxPower + " power: feedback or wiring?"; return 0; }
            status = String.format(Locale.US, "ramping %s %.3f", dir > 0 ? "+" : "-", power);
            return dir * power;
        }

        public boolean done() { return Double.isFinite(plus) && Double.isFinite(minus); }
        public boolean failed() { return power > maxPower; }

        /** Power that holds still: halfway between the two breakaway powers. */
        public double neutral() { return (plus + minus) / 2; }

        /** Friction (static) power either side of the neutral. */
        public double kS() { return (plus - minus) / 2; }
    }

    /** Sensor turns per turret turn from a move between two marks a known angle apart. */
    public static double ratio(double sensorTurnsMoved, double turretDegMoved) {
        if (!(Math.abs(turretDegMoved) >= 30) || !Double.isFinite(sensorTurnsMoved)) return Double.NaN;
        return Math.abs(sensorTurnsMoved * 360 / turretDegMoved);
    }

    /** Spread (max - min) of the readings each time the turret came back to the same target. */
    public static double spread(List<Double> readings) {
        double lo = Double.POSITIVE_INFINITY, hi = Double.NEGATIVE_INFINITY;
        for (double r : readings) { if (!Double.isFinite(r)) return Double.NaN; lo = Math.min(lo, r); hi = Math.max(hi, r); }
        return readings.isEmpty() ? Double.NaN : hi - lo;
    }
}
