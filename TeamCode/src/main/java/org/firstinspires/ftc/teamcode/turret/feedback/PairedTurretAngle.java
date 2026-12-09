package org.firstinspires.ftc.teamcode.turret.feedback;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The true turret angle at power-up from TWO single-turn readings (vernier style). Pure logic.
 *
 * <p>The turret Axon's 4th wire repeats every 360 / 2.5 = 144 deg of turret (80T pinion on the 200T ring). The AndyMark
 * HexBore Absolute Encoder (am-5200), analog output about 0-1 V per shaft turn, repeats every 360 / encRatio deg. One
 * reading alone cannot tell which repeat the turret is in, but the PAIR repeats much less often (with 2.5 and 4: every
 * 720 deg), so inside the turret's travel only one angle fits both. Each Axon candidate (every 144 deg) predicts an
 * encoder reading; the candidate whose prediction matches the measured encoder reading is the angle.
 *
 * <p>It refuses (and the turret falls back to "centre it and press Triangle at INIT") when:
 * <ul>
 *   <li>the two ratios cannot separate the candidates inside the travel (checked from the settings alone:
 *       {@link #minSeparationDeg}), e.g. equal ratios or encoder = 2 x Axon;</li>
 *   <li>no candidate matches within {@link Config#agreeDeg} (a slipped gear, a wrong zero, a wire);</li>
 *   <li>a second candidate also comes close (noise could pick the wrong one);</li>
 *   <li>a reading is missing or outside its voltage band (unplugged reads 0 V).</li>
 * </ul>
 */
public final class PairedTurretAngle {
    public static final class Config {
        /** Off by default: the turret behaves exactly as before (centre mark + Triangle at INIT). */
        public boolean enabled;
        /** Axon shaft turns per turret turn (80T pinion on the 200T ring = 2.5) and its direction (+1 = reading rises turning LEFT). */
        public double axonRatio = 2.5;
        public int axonSign = 1;
        /** Axon single-turn reading (0..1) with the turret on its centre mark. */
        public double axonZero = Double.NaN;
        /** Encoder shaft turns per turret turn. Sam's estimate is 4; Setup 4d measures it. */
        public double encRatio = 4.0;
        /** +1 if the encoder reading rises when the turret turns LEFT. 0 = not measured. */
        public int encSign = 0;
        /** Encoder analog band, volts (spec about 0 to 1 V; measured in Setup 4d). */
        public double encVoltsMin = 0.0, encVoltsMax = Double.NaN, bandMarginVolts = 0.05;
        /** Encoder single-turn reading (0..1) with the turret on its centre mark. */
        public double encZero = Double.NaN;
        /** Turret angles to search, deg (the travel plus a margin, so an out-of-travel start is still found). */
        public double searchMinDeg = -140, searchMaxDeg = 140;
        /** Largest mismatch between the two sensors that still counts as agreeing, turret deg (noise + backlash). */
        public double agreeDeg = 4;
        /** The runner-up candidate must miss by at least this many times agreeDeg. */
        public double uniqueFactor = 2.5;
        /** Setup 4d measured the ratio and checked the solve across the travel. */
        public boolean verified;

        public double searchSpanDeg() { return searchMaxDeg - searchMinDeg; }

        public List<String> problems() {
            List<String> p = new ArrayList<String>();
            if (!(axonRatio >= 1)) p.add("Axon ratio not set");
            if (axonSign != 1 && axonSign != -1) p.add("Axon direction not set");
            if (!Double.isFinite(axonZero)) p.add("Axon centre reading not recorded (Setup 4d)");
            if (!(encRatio > 0)) p.add("encoder ratio not set");
            if (encSign != 1 && encSign != -1) p.add("encoder direction not measured (Setup 4d)");
            if (!(Double.isFinite(encVoltsMin) && Double.isFinite(encVoltsMax) && encVoltsMax - encVoltsMin > 0.3)) p.add("encoder voltage band not measured (Setup 4d)");
            if (!Double.isFinite(encZero)) p.add("encoder centre reading not recorded (Setup 4d)");
            if (!(searchMaxDeg > searchMinDeg)) p.add("search range empty");
            if (!(agreeDeg > 0)) p.add("agreement tolerance not set");
            if (p.isEmpty() && !unique()) p.add(String.format(Locale.US,
                    "ratios %.3g (Axon) and %.3g (encoder) cannot tell every angle apart over %.0f deg: closest wrong angle fits within %.1f deg",
                    axonRatio, encRatio, searchSpanDeg(), minSeparationDeg(axonRatio, encRatio, searchSpanDeg())));
            return p;
        }

        /** The ratios separate every pair of candidates by at least uniqueFactor + 1 tolerances, with no noise. */
        public boolean unique() { return minSeparationDeg(axonRatio, encRatio, searchSpanDeg()) >= (uniqueFactor + 1) * agreeDeg; }
    }

    /**
     * With no noise, how badly the closest WRONG Axon candidate misses the encoder reading, turret deg. Candidates are
     * 360/axonRatio apart; only those inside the span count. Infinite if the Axon alone is unique over the span.
     * Directions do not matter. This is the design margin: noise + backlash must stay well under it.
     */
    public static double minSeparationDeg(double axonRatio, double encRatio, double spanDeg) {
        if (!(axonRatio > 0 && encRatio > 0)) return 0;
        double best = Double.POSITIVE_INFINITY;
        for (int k = 1; k * 360.0 / axonRatio <= spanDeg + 1e-9; k++) {
            double enc = encRatio * k / axonRatio;
            double d = Math.abs(enc - Math.rint(enc)) / encRatio * 360;
            best = Math.min(best, d);
        }
        return best;
    }

    public static final class Result {
        public boolean ok;
        public String why = "";
        /** The turret angle, deg (+ = LEFT), NaN when not ok. */
        public double angleDeg = Double.NaN;
        /** How far the encoder disagrees with the chosen candidate, and with the runner-up, turret deg. */
        public double mismatchDeg = Double.NaN, runnerUpDeg = Double.POSITIVE_INFINITY;
        public int candidates;

        public String describe() {
            return ok ? String.format(Locale.US, "%+.1f deg (sensors agree to %.1f, next fit off by %s)", angleDeg, mismatchDeg,
                    Double.isInfinite(runnerUpDeg) ? "none" : String.format(Locale.US, "%.0f", runnerUpDeg)) : why;
        }
    }

    /** Encoder single-turn reading 0..1 from volts, NaN if outside the band (unplugged, shorted). */
    public static double encoderFraction(Config c, double volts) {
        if (!Double.isFinite(volts) || !(c.encVoltsMax > c.encVoltsMin)) return Double.NaN;
        if (volts < c.encVoltsMin - c.bandMarginVolts || volts > c.encVoltsMax + c.bandMarginVolts) return Double.NaN;
        double f = (volts - c.encVoltsMin) / (c.encVoltsMax - c.encVoltsMin);
        return f - Math.floor(f);
    }

    private static double wrapHalf(double x) { return x - Math.floor(x + 0.5); }

    /**
     * One solve from the two single-turn readings.
     *
     * @param axonFraction Axon shaft reading 0..1 (NaN = none)
     * @param encFraction  encoder shaft reading 0..1 (NaN = none)
     */
    public static Result solve(Config c, double axonFraction, double encFraction) {
        Result r = new Result();
        List<String> p = c.problems();
        if (!p.isEmpty()) { r.why = "NOT SET UP: " + p.get(0); return r; }
        if (!Double.isFinite(axonFraction) || axonFraction < 0 || axonFraction >= 1) { r.why = "no Axon reading"; return r; }
        if (!Double.isFinite(encFraction) || encFraction < 0 || encFraction >= 1) { r.why = "no encoder reading (unplugged? outside its voltage band)"; return r; }
        double period = 360 / c.axonRatio;
        double base = c.axonSign * wrapHalf(axonFraction - c.axonZero) * period;
        double best = Double.NaN, bestMiss = Double.POSITIVE_INFINITY, second = Double.POSITIVE_INFINITY;
        int kMax = (int) Math.ceil(Math.max(Math.abs(c.searchMinDeg), Math.abs(c.searchMaxDeg)) / period) + 1;
        for (int k = -kMax; k <= kMax; k++) {
            double a = base + k * period;
            if (a < c.searchMinDeg || a > c.searchMaxDeg) continue;
            r.candidates++;
            double predicted = c.encZero + c.encSign * c.encRatio * a / 360;
            double miss = Math.abs(wrapHalf(encFraction - predicted)) / c.encRatio * 360;
            if (miss < bestMiss) { second = bestMiss; bestMiss = miss; best = a; }
            else second = Math.min(second, miss);
        }
        r.mismatchDeg = bestMiss;
        r.runnerUpDeg = second;
        if (Double.isNaN(best)) { r.why = "no Axon candidate inside the search range"; return r; }
        if (bestMiss > c.agreeDeg) {
            r.why = String.format(Locale.US, "SENSORS DISAGREE: best fit %+.0f deg misses by %.1f deg (gear slipped? zero wrong?)", best, bestMiss);
            return r;
        }
        if (second < c.uniqueFactor * c.agreeDeg) {
            r.why = String.format(Locale.US, "NOT UNIQUE: two angles fit (%.1f and %.1f deg off)", bestMiss, second);
            return r;
        }
        r.ok = true;
        r.angleDeg = best;
        return r;
    }

    /**
     * Turns per-loop solves into a decision: the angle is only used after it has been the same, with the turret
     * still, for a run of readings; and a running comparison catches a slip during the match.
     */
    public static final class Tracker {
        public int steadyReadings = 10;
        public double steadyMinSec = 0.25, steadySpreadDeg = 1.0, stillDegPerSec = 3;
        /**
         * Before a reference, encoder readings this close to the wrap point (0 V / top of the band) are not used: an
         * unplugged or shorted wire reads there, and so does a reading caught mid-wrap. The pair waits (or falls back).
         */
        public double edgeFraction = 0.02;
        /** A disagreement this big is a fault after only {@link #bigFaultSec}. */
        public double bigFaultDeg = 25, bigFaultSec = 0.1;
        /** Running check after the reference: disagreement this big for this long = fault. */
        public double faultDeg = 8, faultSec = 0.4;

        private final Config c;
        private int count;
        private double first = Double.NaN, firstSec = Double.NaN, lo, hi;
        private double disagreeSince = Double.NaN;
        private boolean distrusted, faulted;
        private String status = "", warning = "";
        private Result last = new Result();

        public Tracker(Config c) {
            this.c = c;
            if (!c.enabled) status = "off";
            else if (!c.verified) { distrusted = true; warning = "TURRET PAIRING ON BUT NOT VERIFIED (Setup 4d): centre the turret, press Triangle"; }
            else if (!c.problems().isEmpty()) { distrusted = true; warning = "TURRET PAIRING NOT USABLE: " + c.problems().get(0) + ". Centre the turret, press Triangle"; }
        }

        /**
         * Before a reference: feed each loop. Returns the angle to reference at once it is steady, else NaN.
         *
         * @param turretRateDegPerSec raw turret speed from the Axon, NaN if unknown
         */
        public double beforeReference(double axonFraction, double encFraction, double turretRateDegPerSec, double nowSec) {
            if (!c.enabled || distrusted) return Double.NaN;
            if (Double.isFinite(encFraction) && (encFraction < edgeFraction || encFraction > 1 - edgeFraction)) {
                reset(); status = "encoder at its wrap point (or unplugged): waiting";
                warning = "TURRET PAIRING: encoder reads at its wrap point or is unplugged. Centre the turret, press Triangle";
                return Double.NaN;
            }
            last = solve(c, axonFraction, encFraction);
            if (!last.ok) { reset(); status = last.why; warning = "TURRET PAIRING: " + last.why + ". Centre the turret, press Triangle"; return Double.NaN; }
            if (!(Double.isFinite(turretRateDegPerSec) && Math.abs(turretRateDegPerSec) <= stillDegPerSec)) { reset(); status = "waiting for the turret to be still"; return Double.NaN; }
            if (count == 0) { first = last.angleDeg; firstSec = nowSec; lo = hi = last.angleDeg; }
            lo = Math.min(lo, last.angleDeg); hi = Math.max(hi, last.angleDeg);
            count++;
            if (hi - lo > steadySpreadDeg) { reset(); status = "readings jumping"; return Double.NaN; }
            if (count < steadyReadings || nowSec - firstSec < steadyMinSec) { status = String.format(Locale.US, "settling %d/%d", count, steadyReadings); return Double.NaN; }
            warning = "";
            status = "found " + last.describe();
            return (lo + hi) / 2;
        }

        private void reset() { count = 0; first = Double.NaN; }

        /**
         * After the reference: compare the counted angle with a fresh solve each loop. Returns true while the counted
         * angle must NOT be trusted (latched until {@link #manualCentre()}).
         */
        public boolean check(double countedDeg, double axonFraction, double encFraction, double nowSec) {
            if (!c.enabled || distrusted) return false;
            if (faulted) return true;
            last = solve(c, axonFraction, encFraction);
            double d = last.ok && Double.isFinite(countedDeg) ? Math.abs(last.angleDeg - countedDeg) : Double.NaN;
            boolean bad = !last.ok || d > faultDeg;
            if (!bad) { disagreeSince = Double.NaN; status = String.format(Locale.US, "check ok (%.1f deg)", d); return false; }
            if (Double.isNaN(disagreeSince)) disagreeSince = nowSec;
            status = last.ok ? String.format(Locale.US, "counted %+.0f vs sensors %+.0f deg", countedDeg, last.angleDeg) : last.why;
            boolean big = !last.ok || d > bigFaultDeg;
            if (nowSec - disagreeSince >= faultSec || big && last.ok && nowSec - disagreeSince >= bigFaultSec) {
                faulted = true;
                warning = "TURRET ANGLE CHECK FAILED (" + status + "): turret stopped. Centre it and confirm (Create + D-pad left)";
            }
            return faulted;
        }

        /**
         * The driver confirmed the centre mark by hand: from now on this run uses today's behaviour and the pairing
         * is only shown, never used to stop the turret.
         */
        public void manualCentre() {
            if (!c.enabled) return;
            distrusted = true;
            faulted = false;
            warning = "";
            status = "centre confirmed by hand: pairing not used this run";
        }

        public boolean faulted() { return faulted; }

        public boolean distrusted() { return distrusted; }

        /** Telemetry: "" when nothing needs attention. */
        public String warning() { return warning; }

        public String status() { return status; }

        public Result last() { return last; }
    }
}
