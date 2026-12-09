package org.firstinspires.ftc.teamcode.scoring;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Setup 7b: measures a ball's speed dip(s) against the motor's own wobble and suggests the counter's settings.
 * Pure logic.
 *
 * <ol>
 *   <li>EMPTY run (no balls, motor running at least {@link #MIN_EMPTY_SEC}): the biggest wobble is the noise.</li>
 *   <li>BALL run: the team feeds a known number of balls one at a time, about a second apart. Every dip bigger than
 *       the noise is recorded. An intake with two shafts on one motor makes TWO dips per ball.</li>
 *   <li>{@link #suggest}: the dips are grouped into balls (the shortest gaps between dips are inside a ball, the
 *       longest are between balls), so it knows the dips per ball and the shaft-to-shaft time. The counter's gap is
 *       set just above the shaft-to-shaft time, so each ball counts once, and well below the ball-to-ball time.</li>
 *   <li>Before saying OK, both recorded runs are played back through a counter with the suggested settings: the
 *       empty run must count 0 and the ball run must count exactly the balls fed.</li>
 * </ol>
 */
public final class IntakeDipTuner {
    public enum Phase { IDLE, EMPTY, BALLS }

    public static final double MIN_EMPTY_SEC = 2.0;
    public static final int MIN_BALLS = 3;
    private static final int MAX_SAMPLES = 30000;

    public static final class Suggestion {
        public boolean ok;
        public String why = "";
        public double noise, smallest, threshold;
        /** Dips per ball (1 or 2 usually), the longest time between dips of ONE ball, the shortest between two balls. */
        public double dipsPerBall = Double.NaN, shaftGapSec = Double.NaN, ballGapSec = Double.NaN;
        /** What the suggested settings counted when the recorded runs were played back. */
        public int replayBalls = -1, replayEmpty = -1;
        public IntakeDipCounter.Config config;
    }

    private final IntakeDipCounter probe;
    private Phase phase = Phase.IDLE;
    private double emptySec, noise, lastNow = Double.NaN;
    private IntakeDipCounter.Dip seen;
    private final List<double[]> dips = new ArrayList<>();   // {depth, seconds, endSec}
    private final List<double[]> emptyTrace = new ArrayList<>(), ballTrace = new ArrayList<>();   // {t, power, speed}
    private int ignored, jams;

    public IntakeDipTuner() {
        IntakeDipCounter.Config loose = new IntakeDipCounter.Config();
        loose.enabled = true;
        loose.dipFraction = 0.04; loose.recoverFraction = 0.02;
        loose.minDipSec = 0; loose.maxDipSec = 1.5; loose.minGapSec = 0;
        probe = new IntakeDipCounter(loose);
    }

    public void start(Phase p) {
        phase = p;
        lastNow = Double.NaN;
        if (p == Phase.EMPTY) { emptySec = 0; noise = 0; probe.resetNoise(); emptyTrace.clear(); }
        if (p == Phase.BALLS) { dips.clear(); ignored = 0; jams = 0; ballTrace.clear(); }
        seen = probe.lastDip();
    }

    public Phase phase() { return phase; }

    /** One loop while the motor runs (power = inward command, speed = measured). */
    public void update(double now, double power, double speed) {
        double dt = Double.isFinite(lastNow) ? Math.max(0, now - lastNow) : 0;
        lastNow = now;
        probe.update(now, power, speed, false);
        IntakeDipCounter.Dip d = probe.lastDip();
        boolean fresh = d != null && d != seen;
        seen = d;
        if (phase == Phase.EMPTY) {
            if (emptyTrace.size() < MAX_SAMPLES) emptyTrace.add(new double[]{now, power, speed});
            if (power >= probe.config().minPower && Double.isFinite(speed)) emptySec += dt;
            noise = Math.max(noise, probe.maxQuietDrop());
            if (fresh && !d.jam) noise = Math.max(noise, d.depth);
        } else if (phase == Phase.BALLS) {
            if (ballTrace.size() < MAX_SAMPLES) ballTrace.add(new double[]{now, power, speed});
            if (fresh) {
                if (d.jam) jams++;
                else if (d.depth > noise * 1.05) dips.add(new double[]{d.depth, d.seconds, d.atSec});
                else ignored++;
            }
        }
    }

    public double noise() { return noise; }

    public double emptySec() { return emptySec; }

    /** Dips recorded in the ball run (two per ball on a two-shaft intake). */
    public int dips() { return dips.size(); }

    public String describe() {
        StringBuilder s = new StringBuilder(String.format(Locale.US, "empty run %.1f s, wobble up to %.0f %%", emptySec, noise * 100));
        s.append(String.format(Locale.US, " | %d dip%s", dips.size(), dips.size() == 1 ? "" : "s"));
        if (!dips.isEmpty()) {
            double lo = 1, hi = 0;
            for (double[] b : dips) { lo = Math.min(lo, b[0]); hi = Math.max(hi, b[0]); }
            s.append(String.format(Locale.US, " (%.0f..%.0f %%)", lo * 100, hi * 100));
        }
        if (ignored > 0) s.append(", ").append(ignored).append(" small ignored");
        if (jams > 0) s.append(", ").append(jams).append(" stalls");
        return s.toString();
    }

    /**
     * The settings to save, starting from {@code base} (motor choice and power floor kept).
     * @param fed how many balls the team fed in the ball run (one at a time, about a second apart)
     */
    public Suggestion suggest(IntakeDipCounter.Config base, int fed) {
        Suggestion s = new Suggestion();
        s.noise = noise;
        s.config = base.copy();
        s.config.tuned = false;
        s.config.enabled = false;
        if (emptySec < MIN_EMPTY_SEC) { s.why = String.format(Locale.US, "run it EMPTY for %.0f s first (Square)", MIN_EMPTY_SEC); return s; }
        if (fed < MIN_BALLS) { s.why = "feed at least " + MIN_BALLS + " balls one at a time (Cross), and set how many on the D-pad"; return s; }
        int n = dips.size();
        if (n < fed) { s.why = String.format(Locale.US, "only %d dips for %d balls: some balls made no dip. Try the other motor", n, fed); return s; }
        if (n > 3 * fed) { s.why = String.format(Locale.US, "%d dips for %d balls: too many. Check the number fed, or feed them further apart", n, fed); return s; }
        s.dipsPerBall = n / (double) fed;

        // Group the dips into balls: the (n - fed) shortest gaps between dips are inside a ball, the rest are between
        // balls. The counter counts a ball's first dip and ignores dips for minGapSec after it, so what matters is the
        // span of one ball's dips (first to last) against the time from one ball's first dip to the next ball's.
        double[] gaps = new double[n - 1];
        for (int i = 1; i < n; i++) gaps[i - 1] = dips.get(i)[2] - dips.get(i - 1)[2];
        double[] sorted = gaps.clone();
        Arrays.sort(sorted);
        int inside = n - fed;
        double cut = inside > 0 ? sorted[inside - 1] : -1;   // gaps up to this are inside a ball
        List<int[]> balls = new ArrayList<>();   // {first dip, last dip}
        if (n % fed == 0) {
            // Every ball made the same number of dips: take them in order (works even when a ball's two dips are
            // further apart than the end of one ball and the start of the next).
            int k = n / fed;
            for (int b = 0; b < fed; b++) balls.add(new int[]{b * k, b * k + k - 1});
        } else {
            int first = 0;
            for (int i = 0; i < n; i++) {
                boolean lastOfBall = i == n - 1 || gaps[i] > cut;
                if (lastOfBall) { balls.add(new int[]{first, i}); first = i + 1; }
            }
        }
        if (balls.size() != fed) {
            s.why = String.format(Locale.US, "could not split %d dips into %d balls: feed them one at a time, about a second apart", n, fed);
            return s;
        }
        double shaft = 0, between = Double.POSITIVE_INFINITY;
        for (int b = 0; b < balls.size(); b++) {
            int[] g = balls.get(b);
            shaft = Math.max(shaft, dips.get(g[1])[2] - dips.get(g[0])[2]);
            if (b > 0) between = Math.min(between, dips.get(g[0])[2] - dips.get(balls.get(b - 1)[0])[2]);
        }
        s.shaftGapSec = inside > 0 ? shaft : Double.NaN;
        s.ballGapSec = between;
        if (between < 0.5) {
            s.why = String.format(Locale.US, "balls %.2f s apart: feed them about a second apart, and check the number fed (%d)", between, fed);
            return s;
        }
        double minGap;
        if (inside > 0) {
            if (between < shaft + 0.25 || between < 1.5 * shaft) {
                s.why = String.format(Locale.US, "one ball's dips span %.2f s, too close to the next ball (%.2f s later): feed the balls further apart", shaft, between);
                return s;
            }
            minGap = Math.max(shaft + Math.max(0.08, 0.3 * shaft), Math.min(0.2, (shaft + between) / 2));
            minGap = Math.min(minGap, (shaft + between) / 2);
        } else {
            minGap = Math.min(0.2, between / 2);
        }

        // Each ball, from the start of its first dip to the end of its last: if the roller does not speed back up
        // between the shafts, the counter sees one long dip, so the stall limit must allow the whole of it.
        // The dip that must be seen is the biggest of each ball (a smaller second one may be missed).
        double smallest = 1, shortest = Double.POSITIVE_INFINITY, longestBall = 0;
        for (int[] g : balls) {
            double biggest = 0;
            for (int i = g[0]; i <= g[1]; i++) { biggest = Math.max(biggest, dips.get(i)[0]); shortest = Math.min(shortest, dips.get(i)[1]); }
            smallest = Math.min(smallest, biggest);
            longestBall = Math.max(longestBall, dips.get(g[1])[2] - (dips.get(g[0])[2] - dips.get(g[0])[1]));
        }
        s.smallest = smallest;
        if (smallest < 0.06 || smallest < 1.5 * noise) {
            s.why = String.format(Locale.US, "ball dips (%.0f %%) are too close to the wobble (%.0f %%): try the other motor", smallest * 100, noise * 100);
            return s;
        }
        s.threshold = (noise + smallest) / 2;
        s.config.dipFraction = s.threshold;
        s.config.recoverFraction = s.threshold / 2;
        s.config.minDipSec = Math.max(0, Math.min(0.1, shortest / 2));
        s.config.maxDipSec = Math.max(0.6, Math.min(2.0, longestBall * 1.5 + 0.1));
        s.config.minGapSec = minGap;
        String bad = s.config.problems();
        if (!bad.isEmpty()) { s.why = bad; return s; }

        // Play both recorded runs back with these settings before trusting them.
        s.replayEmpty = replay(s.config, emptyTrace);
        s.replayBalls = replay(s.config, ballTrace);
        if (s.replayEmpty != 0) {
            s.why = String.format(Locale.US, "played back, the empty run counted %d: wobble too big. Try the other motor", s.replayEmpty);
            return s;
        }
        if (s.replayBalls != fed) {
            s.why = String.format(Locale.US, "played back, it counted %d of the %d balls fed: run the balls again, one at a time", s.replayBalls, fed);
            return s;
        }
        s.config.tuned = true;
        s.config.enabled = true;
        s.ok = true;
        s.why = String.format(Locale.US, "%d of %d counted. Ball at a %.0f %% dip, %s", s.replayBalls, fed, s.threshold * 100,
                inside > 0 ? String.format(Locale.US, "%.1f dips per ball over %.2f s, counted once within %.2f s", s.dipsPerBall, shaft, minGap)
                        : "1 dip per ball");
        return s;
    }

    static int replay(IntakeDipCounter.Config cfg, List<double[]> trace) {
        IntakeDipCounter c = new IntakeDipCounter(cfg.copy());
        int n = 0;
        for (double[] row : trace) if (c.update(row[0], row[1], row[2], false)) n++;
        return n;
    }
}
