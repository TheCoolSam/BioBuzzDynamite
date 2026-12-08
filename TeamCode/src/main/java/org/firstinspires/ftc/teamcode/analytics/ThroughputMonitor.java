package org.firstinspires.ftc.teamcode.analytics;

import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Phase 3 R16: where the time between shots actually goes. Fed the sequencer state and its "waiting for" reason
 * every loop, it accumulates time per state and per wait reason (flywheel, aim, compression, hood, ...) since the
 * last release, the inter-shot intervals, and names the measured bottleneck. Measurement only: it never guesses.
 */
public final class ThroughputMonitor {
    private final Map<String, double[]> perReason = new LinkedHashMap<String, double[]>();   // {total s, cycles}
    private final Map<String, Double> cycle = new LinkedHashMap<String, Double>();
    private double lastNow = Double.NaN, lastShot = Double.NaN, intervalSum;
    private int shots, intervals;

    /**
     * @param state       sequencer state name
     * @param waitingFor  its waiting reason ("" if none)
     * @param active      the driver wants to shoot (holding shoot / auto shooting): only then is waiting a cost
     */
    public void update(double now, String state, String waitingFor, boolean active, boolean released) {
        double dt = Double.isFinite(lastNow) ? Math.max(0, Math.min(0.2, now - lastNow)) : 0;
        lastNow = now;
        if (active && dt > 0) {
            String key = waitingFor != null && !waitingFor.isEmpty() ? "wait: " + reason(waitingFor) : state;
            Double v = cycle.get(key);
            cycle.put(key, (v == null ? 0 : v) + dt);
        }
        if (released) {
            shots++;
            if (Double.isFinite(lastShot)) { intervalSum += now - lastShot; intervals++; }
            lastShot = now;
            for (Map.Entry<String, Double> e : cycle.entrySet()) {
                double[] a = perReason.get(e.getKey());
                if (a == null) { a = new double[2]; perReason.put(e.getKey(), a); }
                a[0] += e.getValue(); a[1]++;
            }
            cycle.clear();
        }
    }

    /** First words of a wait reason, so "aiming (3.1 deg off, need 1.0)" and "aiming (2.0 ...)" count together. */
    static String reason(String w) {
        String s = w.trim();
        int cut = s.length();
        for (char ch : new char[]{'(', ':', ','}) { int i = s.indexOf(ch); if (i > 0) cut = Math.min(cut, i); }
        s = s.substring(0, cut).trim();
        String[] words = s.split(" ");
        return words.length <= 3 ? s : words[0] + " " + words[1] + " " + words[2];
    }

    public int shots() { return shots; }

    public double meanIntervalSec() { return intervals == 0 ? Double.NaN : intervalSum / intervals; }

    /** The reason/state with the largest mean time per shot cycle, "" before the first shot. */
    public String bottleneck() {
        String best = "";
        double bestMean = -1;
        for (Map.Entry<String, double[]> e : perReason.entrySet()) {
            double m = e.getValue()[0] / Math.max(1, shots);
            if (m > bestMean) { bestMean = m; best = e.getKey(); }
        }
        return best;
    }

    public String describe() {
        if (shots == 0) return "no shots yet";
        String b = bottleneck();
        double m = perReason.containsKey(b) ? perReason.get(b)[0] / shots : 0;
        return String.format(Locale.US, "%d shots, %.2f s between shots; most time per shot: %s (%.2f s)", shots, meanIntervalSec(), b, m);
    }
}
