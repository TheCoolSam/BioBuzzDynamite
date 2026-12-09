package org.firstinspires.ftc.teamcode.vision.hive;

import java.util.Locale;

/**
 * Camera position resets (idea 3). Pure logic, inches, odometry (Pinpoint) frame.
 *
 * <p>Pinpoint stays in charge. A hard hit or a wheel slip can shift its x/y, and it never finds its way back. The
 * HIVE does not move, so every clear HIVE sighting is a check: the HIVE cluster seen now should be where the same
 * cluster was seen before. If it consistently appears shifted by e, the robot's x/y is off by e, and Pinpoint is
 * nudged by -e. Heading is not touched (the Pinpoint's IMU heading does not slip in a hit).
 *
 * <ul>
 *   <li><b>Reference</b>: per tag cluster AND per HIVE orientation (a tip moves a cluster, so a new orientation
 *       gets its own reference). Learned from {@link Config#learnSightings} clear sightings, then refined slowly
 *       only while the gap is small.</li>
 *   <li><b>Only clear views</b>: at least {@link Config#minTags} tags, in range, robot slow and turning slowly,
 *       turret angle trusted, HIVE orientation known (not tipping, no conflict).</li>
 *   <li><b>Confirmed first</b>: a gap over {@link Config#minGapIn} must repeat {@link Config#confirmReadings} times
 *       in a row (within {@link Config#agreeIn} of each other) before anything moves.</li>
 *   <li><b>Gentle</b>: each correction is a {@link Config#blend} share of the gap, capped at
 *       {@link Config#maxStepIn}. A big confirmed jump (over {@link Config#bigGapIn}, e.g. after a hit) closes
 *       faster: {@link Config#bigBlend}, capped at {@link Config#bigMaxStepIn}.</li>
 *   <li>Gaps over {@link Config#maxGapIn} are ignored (that is a wrong tag, turret or camera, not a slip).</li>
 * </ul>
 * With {@link Config#enabled} false it still measures and shows the gap, and never moves anything.
 */
public final class CameraPoseCorrector {
    public static final class Config {
        public boolean enabled;
        public int minTags = 2;
        public double maxRangeIn = 120;
        public double maxSpeedInPerSec = 10, maxYawDegPerSec = 30;
        public int learnSightings = 5;
        public double minGapIn = 4, agreeIn = 2.5, maxGapIn = 36;
        public int confirmReadings = 5;
        public double blend = 0.2, maxStepIn = 1.0;
        public double bigGapIn = 12, bigBlend = 0.6, bigMaxStepIn = 8;
        /** How fast a reference follows small gaps (share per sighting). */
        public double refineShare = 0.05;
    }

    /** One compensated HIVE sighting (see HiveTargeting.lastSighting()). */
    public static final class Sighting {
        public int seq, cell, tags;
        public HiveState state = HiveState.UNKNOWN;
        public boolean conflict;
        public double fx = Double.NaN, fy = Double.NaN, rangeIn = Double.NaN, captureSec = Double.NaN;
    }

    public static final class Output {
        /** Add these to the odometry x / y now (0 = nothing). */
        public double nudgeX, nudgeY;
        public String status = "";
    }

    private static final int CELLS = 4, STATES = HiveState.values().length;
    private final Config c;
    private final double[] refX = new double[CELLS * STATES], refY = new double[CELLS * STATES];
    private final int[] refN = new int[CELLS * STATES];
    private double streakX, streakY;
    private int streak;
    private double gapIn = Double.NaN, lastStepIn, totalIn, lastAtSec = Double.NaN;
    private int corrections;
    private String status = "no HIVE sighting yet";

    public CameraPoseCorrector(Config c) { this.c = c; }

    public Config config() { return c; }

    /** Latest measured gap between the camera and Pinpoint, inches (NaN until a reference exists). */
    public double gapIn() { return gapIn; }

    public int corrections() { return corrections; }

    /** Odometry was re-zeroed: every reference is in the old frame, so forget them all. */
    public void forget() {
        java.util.Arrays.fill(refN, 0);
        streak = 0;
        gapIn = Double.NaN;
        status = "odometry reset: relearning";
    }

    public Output update(Sighting s, double speedInPerSec, double yawDegPerSec, boolean turretTrusted, boolean localized, double nowSec) {
        Output o = new Output();
        String why = gate(s, speedInPerSec, yawDegPerSec, turretTrusted, localized);
        if (!why.isEmpty()) { status = "waiting: " + why; o.status = describe(nowSec); return o; }
        int k = s.cell * STATES + s.state.ordinal();
        if (refN[k] < c.learnSightings) {
            refX[k] = (refX[k] * refN[k] + s.fx) / (refN[k] + 1);
            refY[k] = (refY[k] * refN[k] + s.fy) / (refN[k] + 1);
            refN[k]++;
            status = String.format(Locale.US, "learning where the HIVE is (%d/%d)", refN[k], c.learnSightings);
            o.status = describe(nowSec);
            return o;
        }
        double ex = s.fx - refX[k], ey = s.fy - refY[k], e = Math.hypot(ex, ey);
        gapIn = e;
        if (e > c.maxGapIn) { streak = 0; status = String.format(Locale.US, "ignored a %.0f in gap (too big to be a slip)", e); o.status = describe(nowSec); return o; }
        if (e < c.minGapIn) {
            refX[k] += c.refineShare * ex;
            refY[k] += c.refineShare * ey;
            streak = 0;
            status = "agrees";
            o.status = describe(nowSec);
            return o;
        }
        if (streak > 0 && Math.hypot(ex - streakX, ey - streakY) <= c.agreeIn) {
            streakX += (ex - streakX) / (streak + 1);
            streakY += (ey - streakY) / (streak + 1);
            streak++;
        } else { streakX = ex; streakY = ey; streak = 1; }
        if (streak < c.confirmReadings) {
            status = String.format(Locale.US, "gap %.1f in, confirming %d/%d", Math.hypot(streakX, streakY), streak, c.confirmReadings);
            o.status = describe(nowSec);
            return o;
        }
        double m = Math.hypot(streakX, streakY);
        boolean big = m >= c.bigGapIn;
        double step = Math.min(big ? c.bigMaxStepIn : c.maxStepIn, (big ? c.bigBlend : c.blend) * m);
        double sx = streakX / m * step, sy = streakY / m * step;
        if (!c.enabled) {
            status = String.format(Locale.US, "would correct %.1f in (gap %.1f in) but resets are OFF", step, m);
            o.status = describe(nowSec);
            return o;
        }
        o.nudgeX = -sx;
        o.nudgeY = -sy;
        // The pose moves by -step now, so the gap the next sightings show shrinks by the same amount.
        streakX -= sx;
        streakY -= sy;
        corrections++;
        lastStepIn = step;
        totalIn += step;
        lastAtSec = nowSec;
        status = String.format(Locale.US, "CORRECTED %.1f in (gap was %.1f in)", step, m);
        o.status = describe(nowSec);
        return o;
    }

    private String gate(Sighting s, double speed, double yaw, boolean turretTrusted, boolean localized) {
        if (s == null) return "no sighting";
        if (!localized) return "Pinpoint not usable";
        if (!turretTrusted) return "turret angle not trusted";
        if (!(Double.isFinite(s.fx) && Double.isFinite(s.fy))) return "no position in the sighting";
        if (s.cell < 0 || s.cell >= CELLS) return "unknown cluster";
        if (s.tags < c.minTags) return s.tags + " tag(s), need " + c.minTags;
        if (!(s.rangeIn <= c.maxRangeIn)) return "HIVE too far";
        if (!s.state.known() || s.conflict) return "HIVE orientation not settled";
        if (Math.abs(speed) > c.maxSpeedInPerSec) return "driving too fast";
        if (Math.abs(yaw) > c.maxYawDegPerSec) return "turning too fast";
        return "";
    }

    public String describe(double nowSec) {
        String g = Double.isFinite(gapIn) ? String.format(Locale.US, "gap %.1f in", gapIn) : "gap unknown";
        String last = corrections == 0 ? "no corrections" : String.format(Locale.US, "%d corrections, %.0f in total, last %.1f in %.0f s ago",
                corrections, totalIn, lastStepIn, nowSec - lastAtSec);
        return (c.enabled ? "ON" : "OFF (watching only)") + " | " + g + " | " + status + " | " + last;
    }
}
