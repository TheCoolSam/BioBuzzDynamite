package org.firstinspires.ftc.teamcode.analytics;

import java.util.Locale;

/**
 * Phase 3 R19: per-section loop timing on the Control Hub (System.nanoTime, no allocation per loop). Mean (EMA),
 * slow-decaying max, and jitter (EMA of |dt - mean|) for the whole loop and each named section.
 */
public final class LoopProfiler {
    private final String[] names;
    private final double[] mean, max;
    private final long[] start;
    private double loopMean = Double.NaN, loopMax, jitter, lastLoopStartSec = Double.NaN;
    private long loops;

    public LoopProfiler(String... sections) {
        names = sections.clone();
        mean = new double[names.length]; max = new double[names.length]; start = new long[names.length];
    }

    /** Call at the start of every loop with the loop clock (s). */
    public void loopStart(double nowSec) {
        if (Double.isFinite(lastLoopStartSec)) {
            double dt = (nowSec - lastLoopStartSec) * 1000;
            if (Double.isNaN(loopMean)) loopMean = dt;
            jitter += 0.05 * (Math.abs(dt - loopMean) - jitter);
            loopMean += 0.05 * (dt - loopMean);
            loopMax = Math.max(loopMax * 0.995, dt);
            loops++;
        }
        lastLoopStartSec = nowSec;
    }

    public void begin(int section) { start[section] = System.nanoTime(); }

    public void end(int section) {
        double ms = (System.nanoTime() - start[section]) / 1e6;
        mean[section] += 0.05 * (ms - mean[section]);
        max[section] = Math.max(max[section] * 0.995, ms);
    }

    /** Record an externally measured duration (e.g. one solver call), ms. */
    public void record(int section, double ms) {
        mean[section] += 0.05 * (ms - mean[section]);
        max[section] = Math.max(max[section] * 0.995, ms);
    }

    public double loopMeanMs() { return loopMean; }

    public double loopMaxMs() { return loopMax; }

    public double jitterMs() { return jitter; }

    public double sectionMeanMs(int i) { return mean[i]; }

    public double sectionMaxMs(int i) { return max[i]; }

    /** The slowest section by mean time. */
    public String slowest() {
        int b = 0;
        for (int i = 1; i < names.length; i++) if (mean[i] > mean[b]) b = i;
        return names.length == 0 ? "" : names[b];
    }

    public String describe() {
        StringBuilder s = new StringBuilder(String.format(Locale.US, "loop %.0f ms (max %.0f, jitter %.1f)", loopMean, loopMax, jitter));
        for (int i = 0; i < names.length; i++) s.append(String.format(Locale.US, " | %s %.1f/%.1f", names[i], mean[i], max[i]));
        return s.toString();
    }
}
