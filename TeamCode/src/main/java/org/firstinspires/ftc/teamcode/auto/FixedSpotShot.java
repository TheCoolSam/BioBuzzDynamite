package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.vision.hive.HiveState;

import java.util.Locale;

/**
 * Fixed-spot preload shot (Worlds W03). Pure logic. OFF by default.
 *
 * <p>Today the preload is only fired with a valid camera lock on the up CELL. If the Limelight misses the tags in the
 * first seconds, the 20-point tip from the preload is lost. This gate lets the preload fire from a spot the team has
 * MEASURED on a real field, with the turret held on its centre mark, the way a fixed-turret robot shoots in auto:
 *
 * <ul>
 *   <li>Turned on with {@code FIXED_SPOT_SHOT}, and only for the FIRST (preload) shot.</li>
 *   <li>The spot was measured for one CELL ({@link Cell#FAR} or {@link Cell#AUDIENCE}). The drive team says in INIT
 *       which CELL is up (they can see the HIVE). If that is not set, or does not match, the normal vision shot runs.</li>
 *   <li>Pinpoint must say the robot is within {@link Config#positionToleranceIn} of the planned shot spot and within
 *       {@link Config#headingToleranceDeg} of its start heading. Timed legs (no Pinpoint) are never accurate enough.</li>
 *   <li>The turret must be on its centre (within {@link Config#turretToleranceDeg}), or held straight with no feedback.</li>
 *   <li>The camera can still VETO: if a fresh frame says the other CELL is up, or that the centred turret points more
 *       than the aim tolerance away from the CELL, the shot is held.</li>
 * </ul>
 *
 * <p>Shot speed and hood come from the same saved shooter values as today (the bench / shot-map fallback for no
 * distance). Nothing here has been run on the robot.
 */
public final class FixedSpotShot {
    public enum Cell { NOT_SET, FAR, AUDIENCE;
        public Cell next() { return values()[(ordinal() + 1) % values().length]; }
        public static Cell fromNumber(double v) { int i = (int) Math.round(v); return i == 1 ? FAR : i == 2 ? AUDIENCE : NOT_SET; }
        public HiveState upState() { return this == FAR ? HiveState.FAR_UP : this == AUDIENCE ? HiveState.AUDIENCE_UP : HiveState.UNKNOWN; }
    }

    public static final class Config {
        public boolean enabled;
        /** The CELL the spot was measured for (saved with the auto settings). */
        public Cell measuredFor = Cell.NOT_SET;
        public double positionToleranceIn = 2.0, headingToleranceDeg = 2.0, turretToleranceDeg = 1.5;
    }

    public static final class Input {
        /** Which CELL the drive team said is up in INIT (never saved: it starts NOT_SET every INIT). */
        public Cell upInInit = Cell.NOT_SET;
        /** The runner is on the preload SHOOT step (not a later one). */
        public boolean preloadStep;
        public boolean odometryUsable;
        /** Measured and planned position, inches (forward along the start heading, right of it). */
        public double alongIn = Double.NaN, rightIn = Double.NaN, spotAlongIn = Double.NaN, spotRightIn = Double.NaN;
        /** Heading change since START, degrees. */
        public double headingDeg = Double.NaN;
        /** Measured turret angle (NaN = unknown) and whether the turret is a servo held straight with no feedback. */
        public double turretDeg = Double.NaN;
        public boolean turretHeldStraight;
        /** Camera veto inputs: a fresh camera target, its HIVE state, and how far (deg) the camera says the turret is off the CELL (NaN = none). */
        public boolean cameraFresh;
        public HiveState cameraState = HiveState.UNKNOWN;
        public double cameraErrorDeg = Double.NaN, cameraToleranceDeg = Double.NaN;
    }

    public static final class Verdict {
        /** True: hold the turret on its centre and use {@link #allowed} as the aim verdict. False: the normal vision shot. */
        public boolean useFixed;
        public boolean allowed;
        public String why = "";
    }

    private FixedSpotShot() { }

    /** True when this auto should hold the turret centred for the preload (the fixed mode is armed). */
    public static boolean armed(Config c, Cell upInInit) {
        return c.enabled && c.measuredFor != Cell.NOT_SET && upInInit == c.measuredFor;
    }

    public static Verdict decide(Config c, Input in) {
        Verdict v = new Verdict();
        if (!c.enabled) { v.why = "fixed-spot shot off"; return v; }
        if (c.measuredFor == Cell.NOT_SET) { v.why = "fixed spot not measured for a CELL"; return v; }
        if (in.upInInit == Cell.NOT_SET) { v.why = "up CELL not set in INIT: vision shot"; return v; }
        if (in.upInInit != c.measuredFor) { v.why = "spot was measured for the " + c.measuredFor + " CELL, " + in.upInInit + " is up: vision shot"; return v; }
        if (!in.preloadStep) { v.why = "not the preload shot: vision shot"; return v; }
        v.useFixed = true;
        if (!in.odometryUsable) return block(v, "fixed spot needs Pinpoint (timed legs are not accurate)");
        double dx = in.alongIn - in.spotAlongIn, dy = in.rightIn - in.spotRightIn;
        double off = Math.hypot(dx, dy);
        if (!Double.isFinite(off)) return block(v, "position unknown");
        if (off > c.positionToleranceIn) return block(v, String.format(Locale.US, "%.1f in from the fixed spot (need %.1f)", off, c.positionToleranceIn));
        if (!Double.isFinite(in.headingDeg)) return block(v, "heading unknown");
        if (Math.abs(in.headingDeg) > c.headingToleranceDeg) return block(v, String.format(Locale.US, "heading %.1f deg off (need %.1f)", in.headingDeg, c.headingToleranceDeg));
        if (!in.turretHeldStraight) {
            if (!Double.isFinite(in.turretDeg)) return block(v, "turret angle unknown");
            if (Math.abs(in.turretDeg) > c.turretToleranceDeg) return block(v, String.format(Locale.US, "turret %.1f deg from centre (need %.1f)", in.turretDeg, c.turretToleranceDeg));
        }
        if (in.cameraFresh) {
            HiveState want = in.upInInit.upState();
            if (in.cameraState.known() && in.cameraState != want) return block(v, "camera sees the other CELL up (" + in.cameraState + ")");
            if (Double.isFinite(in.cameraErrorDeg) && Double.isFinite(in.cameraToleranceDeg) && Math.abs(in.cameraErrorDeg) > in.cameraToleranceDeg)
                return block(v, String.format(Locale.US, "camera says the fixed aim is %.1f deg off the CELL", in.cameraErrorDeg));
        }
        v.allowed = true;
        v.why = "";
        return v;
    }

    private static Verdict block(Verdict v, String why) { v.allowed = false; v.why = "fixed spot: " + why; return v; }
}
