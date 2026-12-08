package org.firstinspires.ftc.teamcode.scoring;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;

import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Shots that worked: for each ball, distance to the tag -> flywheel speed and hood servo position. Between two
 * saved distances the values are blended; past the ends the nearest one is used. Pure logic.
 */
public final class ShotTable {
    /** Saving closer than this to an existing distance replaces it. */
    public static final double SAME_SPOT_IN = 4;

    private final TreeMap<Double, double[]> pollen = new TreeMap<Double, double[]>(), nectar = new TreeMap<Double, double[]>();

    private TreeMap<Double, double[]> of(BallType type) { return type == BallType.NECTAR ? nectar : pollen; }

    /** {rpm, hood servo position} for this distance, or null when nothing is saved for this ball. */
    public double[] at(BallType type, double rangeIn) {
        TreeMap<Double, double[]> t = of(type);
        if (t.isEmpty() || !Double.isFinite(rangeIn)) return null;
        Map.Entry<Double, double[]> lo = t.floorEntry(rangeIn), hi = t.ceilingEntry(rangeIn);
        if (lo == null) return hi.getValue().clone();
        if (hi == null || hi.getKey().equals(lo.getKey())) return lo.getValue().clone();
        double u = (rangeIn - lo.getKey()) / (hi.getKey() - lo.getKey());
        double[] a = lo.getValue(), b = hi.getValue();
        return new double[]{a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1])};
    }

    public void put(BallType type, double rangeIn, double rpm, double hood) {
        if (!(rangeIn > 0 && rangeIn < 400 && rpm > 0 && rpm < 10000 && hood >= 0 && hood <= 1))
            throw new IllegalArgumentException("Bad shot: " + rangeIn + " in, " + rpm + " rpm, hood " + hood);
        TreeMap<Double, double[]> t = of(type);
        t.subMap(rangeIn - SAME_SPOT_IN, true, rangeIn + SAME_SPOT_IN, true).clear();
        t.put(rangeIn, new double[]{rpm, hood});
    }

    /** {nearest, farthest} saved distance for this ball; null if none (the measured envelope: never extrapolate). */
    public double[] rangeEnds(BallType type) {
        TreeMap<Double, double[]> t = of(type);
        return t.isEmpty() ? null : new double[]{t.firstKey(), t.lastKey()};
    }

    public void clear(BallType type) { of(type).clear(); }

    public int size(BallType type) { return of(type).size(); }

    public String toText() {
        StringBuilder s = new StringBuilder();
        for (BallType type : BallType.values())
            for (Map.Entry<Double, double[]> e : of(type).entrySet())
                s.append(String.format(Locale.US, "%s,%.1f,%.0f,%.4f%n", type, e.getKey(), e.getValue()[0], e.getValue()[1]));
        return s.toString();
    }

    /** Unreadable lines are skipped, so one bad line never costs the other shots. */
    public static ShotTable fromText(String text) {
        ShotTable t = new ShotTable();
        if (text == null) return t;
        for (String line : text.split("\\r?\\n")) {
            String[] v = line.trim().split(",");
            if (v.length != 4) continue;
            try { t.put(BallType.valueOf(v[0]), Double.parseDouble(v[1]), Double.parseDouble(v[2]), Double.parseDouble(v[3])); }
            catch (IllegalArgumentException skip) { /* bad line */ }
        }
        return t;
    }
}
