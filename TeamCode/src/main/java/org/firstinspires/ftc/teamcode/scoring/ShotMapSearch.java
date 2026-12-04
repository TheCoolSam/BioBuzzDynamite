package org.firstinspires.ftc.teamcode.scoring;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * The Shot Map Wizard's brain, pure logic: finds the hood pitch that scores at each distance by bisection
 * from "too high" / "too low" calls, keeps the good points per ball, and writes them in the
 * {@link ShotCalibrationCsv} format.
 *
 * <p>Which hood direction lowers the shot is not assumed: the first two calls teach it. If a "too high"
 * shot gets higher after a move, the search flips its direction and keeps going.
 */
public final class ShotMapSearch {
    public enum Call { HIGH, LOW, GOOD }

    /** Smallest pitch step the search bothers with, degrees. */
    public static final double MIN_STEP_DEG = 0.5;
    /** First move from the starting pitch, degrees. */
    public static final double FIRST_STEP_DEG = 6.0;

    /** One accepted distance. */
    public static final class Point {
        public final double rangeInches, rpm, pitchDeg, gapMm, releaseDelaySec, releaseUncertaintySec;
        public Point(double rangeInches, double rpm, double pitchDeg, double gapMm, double releaseDelaySec, double releaseUncertaintySec) {
            this.rangeInches = rangeInches; this.rpm = rpm; this.pitchDeg = pitchDeg; this.gapMm = gapMm;
            this.releaseDelaySec = releaseDelaySec; this.releaseUncertaintySec = releaseUncertaintySec;
        }
    }

    private double pitchDeg, step = FIRST_STEP_DEG, startPitch;
    /** Latest pitch that shot too high / too low (NaN = not seen yet). */
    private double highAt = Double.NaN, lowAt = Double.NaN;
    /** Sign on the pitch number that lowers the shot; a guess until a HIGH and a LOW bracket it. */
    private int lowerDir = -1;
    private final List<Double> releaseDelays = new ArrayList<Double>();

    public ShotMapSearch(double startPitchDeg) { reset(startPitchDeg); }

    public void reset(double startPitchDeg) {
        pitchDeg = clamp(startPitchDeg); startPitch = pitchDeg;
        step = FIRST_STEP_DEG; highAt = Double.NaN; lowAt = Double.NaN;
        releaseDelays.clear();
    }

    public double pitchDeg() { return pitchDeg; }

    /** Driver nudges the pitch by hand: forget the bracket and search again from here. */
    public void nudge(double deltaDeg) { double d = lowerDir; reset(pitchDeg + deltaDeg); lowerDir = (int) d; }

    /** True once a too-high and a too-low pitch are both known (the search is bisecting). */
    public boolean bracketed() { return Double.isFinite(highAt) && Double.isFinite(lowAt); }

    /** Records the measured release delay of the shot just taken (NaN if the dip was not seen). */
    public void recordReleaseDelay(double sec) { if (Double.isFinite(sec) && sec > 0 && sec < 1) releaseDelays.add(sec); }

    public List<Double> releaseDelays() { return Collections.unmodifiableList(releaseDelays); }

    /**
     * Apply the driver's call for the shot taken at the current pitch. Returns true when the point is
     * accepted (GOOD). HIGH/LOW move the pitch; the answer tells which way that is.
     */
    public boolean call(Call c) {
        if (c == Call.GOOD) return true;
        if (c == Call.HIGH) highAt = pitchDeg; else lowAt = pitchDeg;
        if (bracketed()) {
            // The answer is between a known high and a known low pitch: bisect. This also fixes the direction.
            lowerDir = lowAt > highAt ? 1 : -1;
            step = Math.max(MIN_STEP_DEG, Math.abs(highAt - lowAt) / 2);
            pitchDeg = clamp((highAt + lowAt) / 2);
            return false;
        }
        // Only one kind of miss so far: keep stepping the way that should fix it, a bit further each time.
        int dir = c == Call.HIGH ? lowerDir : -lowerDir;
        double next = clamp(pitchDeg + dir * step);
        if (next == pitchDeg) {
            // Ran into a hood stop still missing the same way: the guessed direction was wrong.
            lowerDir = -lowerDir;
            highAt = Double.NaN; lowAt = Double.NaN;
            next = clamp(startPitch - dir * FIRST_STEP_DEG);
            step = FIRST_STEP_DEG;
        } else {
            step = Math.min(20.0, step * 1.5);
        }
        pitchDeg = next;
        return false;
    }

    /** Teach the hood direction explicitly (+1: a larger pitch number lowers the shot). */
    public void setLowerDirection(int dir) { if (dir != 0) lowerDir = dir > 0 ? 1 : -1; }

    /** Current guess (or, once bracketed, the known) sign that lowers the shot. */
    public int lowerDirection() { return lowerDir; }

    public double step() { return step; }

    /** The point to keep for this distance (call after GOOD). */
    public Point accept(double rangeInches, double rpm, double gapMm) {
        double delay = 0.15, unc = 0.05;
        if (!releaseDelays.isEmpty()) {
            List<Double> s = new ArrayList<Double>(releaseDelays);
            Collections.sort(s);
            delay = s.get(s.size() / 2);
            unc = Math.max(0.02, (s.get(s.size() - 1) - s.get(0)) / 2);
        }
        return new Point(rangeInches, rpm, pitchDeg, gapMm, delay, unc);
    }

    /**
     * Estimated flight time: the ball leaves at about half the wheel's surface speed (one wheel against a
     * fixed hood) at the launch angle for this pitch. Good to about 25 %, which is the uncertainty written.
     */
    public static double flightSec(double rangeInches, double rpm, double pitchDeg, double wheelDiameterIn, double slip) {
        double surface = rpm / 60.0 * Math.PI * wheelDiameterIn;           // in/s
        double horizontal = slip * surface * Math.cos(LauncherSetup.launchRad(Math.toRadians(pitchDeg)));
        return horizontal > 1 ? rangeInches / horizontal : Double.NaN;
    }

    /** CSV text (header + rows) for one ball type, ready for {@link ShotCalibrationCsv}. */
    public static String csv(List<Point> points, double wheelDiameterIn, double slip, double targetHeightIn, double heightTolIn,
                             double settleSec, double rpmToleranceRpm, double rpmStableSec) {
        List<Point> sorted = new ArrayList<Point>(points);
        Collections.sort(sorted, (a, b) -> Double.compare(a.rangeInches, b.rangeInches));
        StringBuilder sb = new StringBuilder(ShotCalibrationCsv.HEADER).append('\n');
        for (Point p : sorted) {
            double flight = flightSec(p.rangeInches, p.rpm, p.pitchDeg, wheelDiameterIn, slip);
            sb.append(String.format(Locale.US, "%.2f,%.1f,%.3f,%.3f,%.3f,%.1f,%.3f,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f%n",
                    p.rangeInches, p.rpm, p.pitchDeg, p.gapMm, settleSec, rpmToleranceRpm, rpmStableSec,
                    flight, 0.25 * flight, p.releaseDelaySec, p.releaseUncertaintySec, targetHeightIn, heightTolIn));
        }
        return sb.toString();
    }

    /** Points of one ball type read back from a saved CSV (so the wizard can add to an earlier session). */
    public static List<Point> parse(String csv) {
        List<Point> out = new ArrayList<Point>();
        if (csv == null) return out;
        String[] lines = csv.split("\\r?\\n");
        for (int i = 1; i < lines.length; i++) {
            String[] c = lines[i].split(",");
            if (c.length != 13) continue;
            out.add(new Point(Double.parseDouble(c[0]), Double.parseDouble(c[1]), Double.parseDouble(c[2]), Double.parseDouble(c[3]),
                    Double.parseDouble(c[9]), Double.parseDouble(c[10])));
        }
        return out;
    }

    /** Replaces any point within 3 in of the new one (re-measuring a distance overwrites it). */
    public static void addOrReplace(List<Point> list, Point p) {
        for (int i = list.size() - 1; i >= 0; i--) if (Math.abs(list.get(i).rangeInches - p.rangeInches) < 3) list.remove(i);
        list.add(p);
    }

    private static double clamp(double deg) { return Math.max(LauncherSetup.PITCH_MIN_DEG, Math.min(LauncherSetup.PITCH_MAX_DEG, deg)); }

    public static String label(BallType t) { return t == BallType.NECTAR ? "nectar" : "pollen"; }
}
