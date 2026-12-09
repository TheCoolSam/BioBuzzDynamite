package org.firstinspires.ftc.teamcode.match;

/**
 * The ball count at the end of autonomous, for the TeleOp ball counter. Like {@link MatchSetup}, it lives as long as
 * the robot app, so it carries from auto into TeleOp. Only a count auto actually knew is kept: if auto ran its intake
 * (it does not count balls coming in), the count is unknown.
 */
public final class BallCountHandoff {
    private static int count = -1;
    private static long atMillis;

    private BallCountHandoff() { }

    /** Auto stop(): what is inside now, -1 when not known. */
    public static synchronized void set(int known) {
        count = known;
        atMillis = System.currentTimeMillis();
    }

    /** The count if it was set in the last {@code maxMinutes}, else -1. */
    public static synchronized int take(double maxMinutes) {
        if (count < 0) return -1;
        double min = (System.currentTimeMillis() - atMillis) / 60000.0;
        return min <= maxMinutes ? count : -1;
    }

    public static synchronized void clear() { count = -1; }
}
