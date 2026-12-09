package org.firstinspires.ftc.teamcode.scoring;

import java.util.Locale;

/**
 * Learns the moving-shot lead (MatchSettings.leadScale, the "lead" trim) from touchpad calls on shots fired while
 * driving. Pure logic.
 *
 * <p>The idea: a moving robot gives the ball its own speed. If the lead is too small the ball lands where the robot
 * was carrying it: driving toward the HIVE -> LONG, away -> SHORT, sliding left (of the shot line) -> LEFT, right ->
 * RIGHT. Too much lead does the opposite. So each miss, compared with how the robot was moving along that line,
 * says "more lead" or "less lead". The lead moves by a step that halves every time the answer flips (a binary search),
 * so a handful of passes settles it. The lead scales the flight time too, so this also corrects the flight times
 * worked out from physics ({@link FlightPhysics}).
 * <ul>
 *   <li>A miss along a line the robot was hardly moving on (under {@link Config#minSpeedInPerSec}) is not caused by
 *       the motion: it changes nothing (that is the stationary shot map's job, Setup 8).</li>
 *   <li>MADE changes nothing and counts toward the hit rate.</li>
 *   <li>A small swipe ("missed by a little") moves half a step.</li>
 * </ul>
 */
public final class LeadLearner {
    public static final class Config {
        public double minSpeedInPerSec = 4;
        public double startStep = 0.25, minStep = 0.03;
        public double minScale = 0.3, maxScale = 2.5;
        /** Settled: at least this many motion calls and the step down to {@link #doneStep}, or 5 of the last 6 made. */
        public int doneCalls = 8;
        public double doneStep = 0.07;
        /** Speed bands for the hit rate, in/s (upper edges). */
        public double[] bands = {8, 13, 18, 25, 40};
    }

    /** The robot's motion when the ball left. */
    public static final class Shot {
        public double vForward, vLeft, turretDeg, distanceIn = Double.NaN;
        public Shot(double vForward, double vLeft, double turretDeg) { this.vForward = vForward; this.vLeft = vLeft; this.turretDeg = turretDeg; }
        public double speed() { return Math.hypot(vForward, vLeft); }
        /** Speed along the shot line, + toward the HIVE. */
        public double toward() { double a = Math.toRadians(turretDeg); return vForward * Math.cos(a) + vLeft * Math.sin(a); }
        /** Speed across the shot line, + to the shot's LEFT. */
        public double across() { double a = Math.toRadians(turretDeg); return -vForward * Math.sin(a) + vLeft * Math.cos(a); }
    }

    private final Config c;
    private double scale, step;
    private int lastDir, calls, motionCalls;
    private final int[] made, total;
    private final boolean[] recent = new boolean[6];
    private int recentN;

    public LeadLearner(Config c, double startScale) {
        this.c = c;
        this.scale = clamp(Double.isFinite(startScale) ? startScale : 1);
        this.step = c.startStep;
        made = new int[c.bands.length]; total = new int[c.bands.length];
    }

    public double scale() { return scale; }
    public double step() { return step; }
    public int calls() { return calls; }
    public int motionCalls() { return motionCalls; }

    /** @return what happened, for the screen */
    public String record(Shot s, TouchpadCall.Call call) {
        if (s == null || call == null) return "";
        calls++;
        int band = band(s.speed());
        boolean moving = s.speed() >= c.minSpeedInPerSec;
        if (moving && band >= 0) { total[band]++; if (call.made()) made[band]++; }
        if (moving) { recent[recentN % recent.length] = call.made(); recentN++; }
        if (call.made()) return moving ? String.format(Locale.US, "MADE at %.0f in/s, lead stays %.2f", s.speed(), scale) : "MADE (robot still)";
        double v;
        int missSign;
        switch (call.kind) {
            case LONG: v = s.toward(); missSign = 1; break;
            case SHORT: v = s.toward(); missSign = -1; break;
            case LEFT: v = s.across(); missSign = 1; break;
            default: v = s.across(); missSign = -1; break;
        }
        if (Math.abs(v) < c.minSpeedInPerSec)
            return String.format(Locale.US, "%s: the robot was hardly moving along that line (%.0f in/s), lead unchanged", call.kind, Math.abs(v));
        motionCalls++;
        int dir = missSign * v > 0 ? 1 : -1;   // the ball kept the robot's motion: more lead
        if (lastDir != 0 && dir != lastDir) step = Math.max(c.minStep, step / 2);
        lastDir = dir;
        double move = step * (call.size == TouchpadCall.Size.SMALL ? 0.5 : 1);
        double before = scale;
        scale = clamp(scale + dir * move);
        return String.format(Locale.US, "%s at %.0f in/s: %s lead, %.2f -> %.2f", call.kind, Math.abs(v), dir > 0 ? "MORE" : "LESS", before, scale);
    }

    public boolean settled() {
        if (motionCalls >= c.doneCalls && step <= c.doneStep) return true;
        if (recentN >= recent.length) { int m = 0; for (boolean b : recent) if (b) m++; return m >= 5; }
        return false;
    }

    /**
     * Fastest speed (in/s, a band's upper edge) up to which every band has at least {@code minShots} moving shots and
     * at least {@code minRate} of them made; NaN if not even the first band qualifies.
     */
    public double fastestGood(int minShots, double minRate) {
        double best = Double.NaN;
        for (int i = 0; i < c.bands.length; i++) {
            if (total[i] == 0) continue;   // nobody drove at this speed: no proof either way, look faster
            if (total[i] < minShots || made[i] < minRate * total[i]) break;
            best = c.bands[i];
        }
        return best;
    }

    public String bands() {
        StringBuilder b = new StringBuilder();
        double lo = c.minSpeedInPerSec;
        for (int i = 0; i < c.bands.length; i++) {
            if (total[i] > 0) b.append(String.format(Locale.US, "%s%.0f-%.0f in/s %d/%d", b.length() > 0 ? ", " : "", lo, c.bands[i], made[i], total[i]));
            lo = c.bands[i];
        }
        return b.length() == 0 ? "no moving shots yet" : b.toString();
    }

    private int band(double speed) {
        if (speed < c.minSpeedInPerSec) return -1;
        for (int i = 0; i < c.bands.length; i++) if (speed < c.bands[i]) return i;
        return c.bands.length - 1;
    }

    private double clamp(double v) { return Math.max(c.minScale, Math.min(c.maxScale, v)); }
}
