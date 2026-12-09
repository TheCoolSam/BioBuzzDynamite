package org.firstinspires.ftc.teamcode.scoring;

import java.util.Locale;

/**
 * PS5 touchpad shot calls. Pure logic (the OpMode passes the gamepad's touchpad fields in).
 *
 * <ul>
 *   <li><b>Click the touchpad</b> (press it down until it clicks) = MADE. A finger only resting on the pad never counts,
 *       so a call cannot be logged by accident.</li>
 *   <li><b>Swipe</b> one finger and lift it = the direction the ball MISSED: up = LONG, down = SHORT, left = LEFT,
 *       right = RIGHT. A short swipe (under about half the pad) = missed by a little, a long one = by a lot.</li>
 *   <li>A swipe that is too short, too slow or too diagonal is ignored and reported as {@link #lastIgnored()}, so the
 *       driver can swipe again. A touch with two fingers is never a call (two fingers held = "finish this step").</li>
 * </ul>
 * The SDK's touchpad y can point either way, so the Tune OpMode asks for one swipe up and one swipe right at the start
 * and saves the signs ({@link #learnSigns}).
 */
public final class TouchpadCall {
    public enum Kind { MADE, LONG, SHORT, LEFT, RIGHT }
    public enum Size { NONE, SMALL, BIG }

    public static final class Call {
        public final Kind kind;
        public final Size size;
        /** Swipe length in pad units (the pad is 2 wide, 2 tall); 0 for a click. */
        public final double length;
        public Call(Kind kind, Size size, double length) { this.kind = kind; this.size = size; this.length = length; }
        public boolean made() { return kind == Kind.MADE; }
        @Override public String toString() {
            return kind == Kind.MADE ? "MADE" : String.format(Locale.US, "%s (%s)", kind, size == Size.BIG ? "a lot" : "a little");
        }
    }

    public static final class Config {
        /** Shortest swipe that counts, pad units (the pad is 2 units wide). */
        public double minSwipe = 0.35;
        /** At or above this the miss is "a lot". */
        public double bigSwipe = 1.0;
        /** Slower swipes are ignored (a finger dragged around while thinking), s. */
        public double maxSwipeSec = 1.2;
        /** The main axis must be this many times the other one. */
        public double straightness = 1.5;
        /** Nothing counts this soon after a call, s (a bounce of the click, a second finger). */
        public double quietSec = 0.3;
        /** +1 if the SDK reports up as +y, -1 if up is -y. +1 if right is +x. */
        public int ySign = 1, xSign = 1;
    }

    private final Config c;
    private boolean down, clickedThisTouch, lastClick;
    private double x0, y0, t0, lastX, lastY, lastCallSec = -10;
    private String ignored = "";

    public TouchpadCall(Config c) { this.c = c; }

    public Config config() { return c; }

    /** Why the last swipe was not counted ("" = nothing ignored since the last call). */
    public String lastIgnored() { return ignored; }

    /**
     * Call every loop.
     *
     * @param finger  touchpad_finger_1 (a finger is on the pad)
     * @param x       touchpad_finger_1_x, -1..1
     * @param y       touchpad_finger_1_y, -1..1
     * @param click   touchpad (the pad is pressed down)
     * @return the call made this loop, or null
     */
    public Call update(double now, boolean finger, double x, double y, boolean click) { return update(now, finger, x, y, click, false); }

    /** As above; a second finger on the pad (the "finish step" hold) voids the touch, so it is never read as a swipe. */
    public Call update(double now, boolean finger, double x, double y, boolean click, boolean finger2) {
        Call out = null;
        if (finger2 && down) clickedThisTouch = true;
        boolean clickEdge = click && !lastClick;
        lastClick = click;
        if (clickEdge) {
            clickedThisTouch = true;
            if (now - lastCallSec >= c.quietSec) { out = new Call(Kind.MADE, Size.NONE, 0); lastCallSec = now; ignored = ""; }
        }
        if (finger && Double.isFinite(x) && Double.isFinite(y)) {
            if (!down) { down = true; x0 = x; y0 = y; t0 = now; clickedThisTouch = click || finger2; }
            lastX = x; lastY = y;
        } else if (down) {
            down = false;
            if (!clickedThisTouch && out == null) out = swipe(now);
            clickedThisTouch = false;
        }
        return out;
    }

    private Call swipe(double now) {
        double dx = c.xSign * (lastX - x0), dy = c.ySign * (lastY - y0), len = Math.hypot(dx, dy);
        if (len < c.minSwipe) return null;   // a touch, not a swipe: say nothing
        if (now - t0 > c.maxSwipeSec) { ignored = "swipe too slow: swipe again, quicker"; return null; }
        if (now - lastCallSec < c.quietSec) return null;
        double ax = Math.abs(dx), ay = Math.abs(dy);
        if (Math.max(ax, ay) < c.straightness * Math.min(ax, ay)) { ignored = "diagonal swipe: swipe straight up, down, left or right"; return null; }
        Kind k = ay >= ax ? (dy > 0 ? Kind.LONG : Kind.SHORT) : (dx > 0 ? Kind.RIGHT : Kind.LEFT);
        lastCallSec = now;
        ignored = "";
        return new Call(k, len >= c.bigSwipe ? Size.BIG : Size.SMALL, len);
    }

    /**
     * Sign check: the driver was asked to swipe UP (or RIGHT). Raw start/end of that swipe set the sign. Returns false
     * if the swipe was too short or not along the asked axis.
     */
    public static boolean learnSigns(Config c, boolean askedUp, double rawDx, double rawDy) {
        double main = askedUp ? rawDy : rawDx, other = askedUp ? rawDx : rawDy;
        if (Math.abs(main) < c.minSwipe || Math.abs(main) < c.straightness * Math.abs(other)) return false;
        if (askedUp) c.ySign = main > 0 ? 1 : -1; else c.xSign = main > 0 ? 1 : -1;
        return true;
    }

    /** Raw (unsigned) movement of the last finished touch, for the sign check: {dx, dy}. */
    public double[] lastRawMove() { return new double[]{lastX - x0, lastY - y0}; }

    public boolean fingerDown() { return down; }
}
