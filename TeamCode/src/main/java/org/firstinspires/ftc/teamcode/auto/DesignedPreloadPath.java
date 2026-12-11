package org.firstinspires.ftc.teamcode.auto;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * The pre-designed path for "BIOBUZZ Auto: Preload + Park". Every number the robot drives is here, in one place.
 * Nothing is set in INIT: change a number here, rebuild, and run it again.
 *
 * <p><b>Where the numbers come from:</b> Sam's field sketch (Dec 10), RED side. Tiles are 24 in. All numbers are inches
 * from where the CENTRE of the robot is at the start: FORWARD = the way the robot faces at the start (toward the HIVE),
 * LEFT = to the robot's left. The robot keeps facing forward the whole time (it strafes, never turns).
 *
 * <p><b>Start:</b> back against the RED near wall, in the 3rd tile column from the left wall (the column whose right edge
 * lines up with the HIVE's red half), facing the HIVE. In the sketch the robot's centre is about 57 in (2.4 tiles) from the
 * left wall.
 *
 * <p><b>Path</b> (each leg is a straight line, one direction at a time):
 * <ol>
 *   <li>SHOT: forward 28 in (about 1.2 tiles) to the yellow dot, about 7 in short of the HIVE. Shoot the preload there.</li>
 *   <li>LANE: left 31 in (1.3 tiles). The robot now sits in a lane about 26 in from the left wall, which keeps about
 *       12 in between the robot and the HIVE frame on one side and the wall's tag post on the other, for an 18 in robot.</li>
 *   <li>PARK ROW: forward 71 in (about 3 tiles) along that lane, past the HIVE, to the row of the red base.</li>
 *   <li>PARK: left 16 in into the red base on the left wall. The robot's centre ends about 10 in from the wall.</li>
 * </ol>
 * In total: forward 99 in (4.1 tiles) and left 47 in (2 tiles), going LEFT FIRST so the robot never drives up the
 * HIVE's side. "Left 3 tiles" from this start would put the robot's centre about 15 in past the left wall, so this uses
 * the 2 tiles that reach the red base.
 *
 * <p><b>Blue:</b> in the sketch the field is the same when turned half a turn (the blue base is on the RIGHT wall, the
 * other end), so a Blue robot started in the matching spot on the far wall drives exactly the same forward/left path.
 * If your Blue start is instead the mirror image of the red one, set {@link #BLUE_FLIPS_SIDEWAYS} to true.
 */
public final class DesignedPreloadPath {
    private DesignedPreloadPath() { }

    /** Forward to the shot spot (the yellow dot in the sketch). */
    public static final double SHOT_FORWARD_IN = 28.0;
    /** Sideways at the shot spot (0 = straight ahead of the start). */
    public static final double SHOT_LEFT_IN = 0.0;
    /** How far left of the start line the robot drives up the field, clear of the HIVE. */
    public static final double LANE_LEFT_IN = 31.0;
    /** Forward, from the start, to the middle of the red base's row. */
    public static final double PARK_FORWARD_IN = 99.0;
    /** Left, from the start, to the parked spot in the red base (robot centre about 10 in from the wall). */
    public static final double PARK_LEFT_IN = 47.0;
    /** False: Blue drives the same path (field turned half a turn). True: Blue mirrors every sideways move. */
    public static final boolean BLUE_FLIPS_SIDEWAYS = false;

    /** One stop on the path, inches from the start (centre of the robot). */
    public static final class Point {
        public final String name;
        public final double forwardIn, leftIn;

        public Point(String name, double forwardIn, double leftIn) {
            this.name = name; this.forwardIn = forwardIn; this.leftIn = leftIn;
        }
    }

    /** The shot spot. */
    public static Point shot() { return new Point("SHOT", SHOT_FORWARD_IN, SHOT_LEFT_IN); }

    /** The parking legs after the shot, in order. */
    public static List<Point> parkPoints() {
        List<Point> p = new ArrayList<Point>();
        p.add(new Point("LANE", SHOT_FORWARD_IN, LANE_LEFT_IN));
        p.add(new Point("PARK ROW", PARK_FORWARD_IN, LANE_LEFT_IN));
        p.add(new Point("PARK", PARK_FORWARD_IN, PARK_LEFT_IN));
        return Collections.unmodifiableList(p);
    }

    /** -1 when this alliance mirrors sideways moves, otherwise 1. */
    public static double sideways(boolean blue) { return blue && BLUE_FLIPS_SIDEWAYS ? -1.0 : 1.0; }

    /** Empty when the numbers make a usable path: every leg moves one way only and stays on the field. */
    public static List<String> problems() {
        List<String> out = new ArrayList<String>();
        List<Point> all = new ArrayList<Point>();
        all.add(new Point("START", 0, 0));
        all.add(shot());
        all.addAll(parkPoints());
        for (int i = 0; i < all.size(); i++) {
            Point p = all.get(i);
            if (!finite(p.forwardIn) || !finite(p.leftIn)) { out.add(p.name + " is not a number"); continue; }
            if (p.forwardIn < 0 || p.forwardIn > 140) out.add(p.name + " forward must be 0 to 140 in");
            if (Math.abs(p.leftIn) > 140) out.add(p.name + " sideways must be within 140 in");
            if (i == 0) continue;
            Point q = all.get(i - 1);
            boolean f = p.forwardIn != q.forwardIn, s = p.leftIn != q.leftIn;
            if (f && s) out.add(q.name + " -> " + p.name + " moves forward AND sideways: split it into two points");
            if (!f && !s && i > 1) out.add(q.name + " -> " + p.name + " does not move");
        }
        return out;
    }

    /** The path in tiles, for the INIT screen. */
    public static String describe(boolean blue) {
        double side = sideways(blue);
        StringBuilder b = new StringBuilder();
        Point prev = new Point("START", 0, 0);
        List<Point> all = new ArrayList<Point>();
        all.add(shot());
        all.addAll(parkPoints());
        for (Point p : all) {
            if (b.length() > 0) b.append(", ");
            double df = p.forwardIn - prev.forwardIn, dl = (p.leftIn - prev.leftIn) * side;
            if (df != 0) b.append(String.format(Locale.US, "%s %.1f tiles", df > 0 ? "fwd" : "back", Math.abs(df) / 24.0));
            else b.append(String.format(Locale.US, "%s %.1f tiles", dl > 0 ? "left" : "right", Math.abs(dl) / 24.0));
            b.append(" (").append(p.name).append(")");
            if (p.name.equals("SHOT")) b.append(" SHOOT");
            prev = p;
        }
        return b.toString();
    }

    private static boolean finite(double v) { return !Double.isNaN(v) && !Double.isInfinite(v); }
}
