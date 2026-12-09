package org.firstinspires.ftc.teamcode.scoring;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * Moving shots (M2): how long a ball flies at each distance, MEASURED (slow-motion video of stationary shots, entered
 * in "Setup 9: Moving Shots"). Pure logic.
 *
 * <p>Flight time = from the ball leaving the flywheel to reaching the opening. The time from the feeder starting to
 * the ball leaving is the separate release delay (shot log column release_delay_s).
 *
 * <p>Lookup interpolates linearly between measured distances and NEVER extrapolates: a distance more than
 * {@link #marginIn} outside the measured rows returns NaN (moving shot refused). One table per ball type; a ball type
 * with no rows of its own uses the other type's rows only if {@link #shareTypes} is on (off by default: NECTAR and
 * POLLEN may fly differently).
 */
public final class FlightTimeTable {
    public static final String FILE = "biobuzz_flight_times.txt";
    /** Plausible flight times, s. Anything outside is rejected as a typo. */
    public static final double MIN_SEC = 0.05, MAX_SEC = 2.0;

    public static final class Row {
        public final BallType type;
        public final double distanceIn, flightSec;
        public Row(BallType type, double distanceIn, double flightSec) { this.type = type; this.distanceIn = distanceIn; this.flightSec = flightSec; }
    }

    private final List<Row> rows = new ArrayList<Row>();
    /** Lookups this far past the measured ends still clamp to the end value, inches. */
    public double marginIn = 6;
    public boolean shareTypes;

    /** Adds or replaces the row at this distance (within 1 in). Returns false (and changes nothing) for bad values. */
    public boolean put(BallType type, double distanceIn, double flightSec) {
        if (type == null || !(distanceIn > 6 && distanceIn < 250) || !(flightSec >= MIN_SEC && flightSec <= MAX_SEC)) return false;
        remove(type, distanceIn);
        rows.add(new Row(type, distanceIn, flightSec));
        Collections.sort(rows, new Comparator<Row>() {
            @Override public int compare(Row a, Row b) {
                int t = a.type.compareTo(b.type);
                return t != 0 ? t : Double.compare(a.distanceIn, b.distanceIn);
            }
        });
        return true;
    }

    public boolean remove(BallType type, double distanceIn) {
        for (int i = 0; i < rows.size(); i++) {
            Row r = rows.get(i);
            if (r.type == type && Math.abs(r.distanceIn - distanceIn) < 1) { rows.remove(i); return true; }
        }
        return false;
    }

    public List<Row> rows(BallType type) {
        List<Row> out = new ArrayList<Row>();
        for (Row r : rows) if (r.type == type) out.add(r);
        if (out.isEmpty() && shareTypes) for (Row r : rows) if (r.type != type) out.add(r);
        return out;
    }

    public int size() { return rows.size(); }

    public int size(BallType type) { int n = 0; for (Row r : rows) if (r.type == type) n++; return n; }

    /** Measured flight time at this distance, s; NaN when there is no row or the distance is outside the measured range. */
    public double flightSec(BallType type, double distanceIn) {
        if (!Double.isFinite(distanceIn)) return Double.NaN;
        List<Row> r = rows(type);
        if (r.isEmpty()) return Double.NaN;
        Row first = r.get(0), last = r.get(r.size() - 1);
        if (distanceIn < first.distanceIn - marginIn || distanceIn > last.distanceIn + marginIn) return Double.NaN;
        if (distanceIn <= first.distanceIn) return first.flightSec;
        if (distanceIn >= last.distanceIn) return last.flightSec;
        for (int i = 1; i < r.size(); i++) {
            Row a = r.get(i - 1), b = r.get(i);
            if (distanceIn <= b.distanceIn) {
                double f = (distanceIn - a.distanceIn) / (b.distanceIn - a.distanceIn);
                return a.flightSec + f * (b.flightSec - a.flightSec);
            }
        }
        return last.flightSec;
    }

    /** "TYPE,distance_in,flight_s" per line; '#' starts a comment. */
    public String toText() {
        StringBuilder b = new StringBuilder("# ball,distance_in,flight_s (slow-motion video, wheel to opening)\n");
        for (Row r : rows) b.append(String.format(Locale.US, "%s,%.1f,%.3f%n", r.type, r.distanceIn, r.flightSec));
        return b.toString();
    }

    /** Bad lines are skipped (never a crash on a hand-edited file). */
    public static FlightTimeTable fromText(String text) {
        FlightTimeTable t = new FlightTimeTable();
        if (text == null) return t;
        for (String line : text.split("\n")) {
            String s = line.trim();
            if (s.isEmpty() || s.startsWith("#")) continue;
            String[] p = s.split(",");
            if (p.length < 3) continue;
            try { t.put(BallType.valueOf(p[0].trim().toUpperCase(Locale.US)), Double.parseDouble(p[1].trim()), Double.parseDouble(p[2].trim())); }
            catch (RuntimeException e) { /* skip */ }
        }
        return t;
    }

    public String describe(BallType type) {
        List<Row> r = rows(type);
        if (r.isEmpty()) return type + ": no flight times";
        StringBuilder b = new StringBuilder(type.toString()).append(':');
        for (Row x : r) b.append(String.format(Locale.US, " %.0fin=%.2fs", x.distanceIn, x.flightSec));
        return b.toString();
    }
}
