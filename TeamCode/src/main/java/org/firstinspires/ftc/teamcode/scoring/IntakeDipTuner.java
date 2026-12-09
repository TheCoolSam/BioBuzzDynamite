package org.firstinspires.ftc.teamcode.scoring;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Setup 7b: measures how big a ball's speed dip is compared with the motor's own wobble, and suggests the counter's
 * threshold. Pure logic.
 *
 * <ol>
 *   <li>EMPTY run (no balls, motor running at least {@link #MIN_EMPTY_SEC}): the biggest wobble is the noise.</li>
 *   <li>BALL run: feed balls one at a time; every dip bigger than the noise is recorded as a ball.</li>
 *   <li>{@link #suggest}: threshold halfway between the noise and the smallest ball dip. Refused when the two are too
 *       close to tell apart (then try the other motor).</li>
 * </ol>
 */
public final class IntakeDipTuner {
    public enum Phase { IDLE, EMPTY, BALLS }

    public static final double MIN_EMPTY_SEC = 2.0;
    public static final int MIN_BALLS = 3;

    public static final class Suggestion {
        public boolean ok;
        public String why = "";
        public double noise, smallest, threshold;
        public IntakeDipCounter.Config config;
    }

    private final IntakeDipCounter probe;
    private Phase phase = Phase.IDLE;
    private double emptySec, noise, lastNow = Double.NaN;
    private IntakeDipCounter.Dip seen;
    private final List<double[]> balls = new ArrayList<>();   // {depth, seconds}
    private int ignored, jams;

    public IntakeDipTuner() {
        IntakeDipCounter.Config loose = new IntakeDipCounter.Config();
        loose.enabled = true;
        loose.dipFraction = 0.04; loose.recoverFraction = 0.02;
        loose.minDipSec = 0; loose.maxDipSec = 0.8; loose.minGapSec = 0;
        probe = new IntakeDipCounter(loose);
    }

    public void start(Phase p) {
        phase = p;
        lastNow = Double.NaN;
        if (p == Phase.EMPTY) { emptySec = 0; noise = 0; probe.resetNoise(); }
        if (p == Phase.BALLS) { balls.clear(); ignored = 0; jams = 0; }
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
            if (power >= probe.config().minPower && Double.isFinite(speed)) emptySec += dt;
            noise = Math.max(noise, probe.maxQuietDrop());
            if (fresh && !d.jam) noise = Math.max(noise, d.depth);
        } else if (phase == Phase.BALLS && fresh) {
            if (d.jam) jams++;
            else if (d.depth > noise * 1.05) balls.add(new double[]{d.depth, d.seconds});
            else ignored++;
        }
    }

    public double noise() { return noise; }

    public double emptySec() { return emptySec; }

    public int balls() { return balls.size(); }

    public String describe() {
        StringBuilder s = new StringBuilder(String.format(Locale.US, "empty run %.1f s, wobble up to %.0f %%", emptySec, noise * 100));
        s.append(String.format(Locale.US, " | %d ball dip%s", balls.size(), balls.size() == 1 ? "" : "s"));
        if (!balls.isEmpty()) {
            double lo = 1, hi = 0;
            for (double[] b : balls) { lo = Math.min(lo, b[0]); hi = Math.max(hi, b[0]); }
            s.append(String.format(Locale.US, " (%.0f..%.0f %%)", lo * 100, hi * 100));
        }
        if (ignored > 0) s.append(", ").append(ignored).append(" small ignored");
        if (jams > 0) s.append(", ").append(jams).append(" stalls");
        return s.toString();
    }

    /** The settings to save, starting from {@code base} (motor choice, power floor and timing kept). */
    public Suggestion suggest(IntakeDipCounter.Config base) {
        Suggestion s = new Suggestion();
        s.noise = noise;
        s.config = base.copy();
        s.config.tuned = false;
        s.config.enabled = false;
        if (emptySec < MIN_EMPTY_SEC) { s.why = String.format(Locale.US, "run it EMPTY for %.0f s first (Square)", MIN_EMPTY_SEC); return s; }
        if (balls.size() < MIN_BALLS) { s.why = "feed at least " + MIN_BALLS + " balls one at a time (Cross)"; return s; }
        double smallest = 1, shortest = Double.POSITIVE_INFINITY, longest = 0;
        for (double[] b : balls) { smallest = Math.min(smallest, b[0]); shortest = Math.min(shortest, b[1]); longest = Math.max(longest, b[1]); }
        s.smallest = smallest;
        if (smallest < 0.06 || smallest < 1.5 * noise) {
            s.why = String.format(Locale.US, "ball dips (%.0f %%) are too close to the wobble (%.0f %%): try the other motor", smallest * 100, noise * 100);
            return s;
        }
        s.threshold = (noise + smallest) / 2;
        s.config.dipFraction = s.threshold;
        s.config.recoverFraction = s.threshold / 2;
        s.config.minDipSec = Math.max(0, Math.min(0.1, shortest / 2));
        s.config.maxDipSec = Math.max(0.4, Math.min(1.5, longest * 2));
        s.config.tuned = true;
        s.config.enabled = true;
        s.ok = s.config.problems().isEmpty();
        s.why = s.ok ? String.format(Locale.US, "count a ball at a %.0f %% dip (wobble %.0f %%, smallest ball %.0f %%)", s.threshold * 100, noise * 100, smallest * 100)
                : s.config.problems();
        if (!s.ok) { s.config.tuned = false; s.config.enabled = false; }
        return s;
    }
}
