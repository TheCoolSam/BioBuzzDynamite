package org.firstinspires.ftc.teamcode.match;

import java.util.Locale;

/**
 * TeleOp match clock (Worlds W01). Pure logic. Counts down the 2:00 TeleOp from the moment START is pressed and fires
 * each cue ONCE as its time is crossed, so the drivers feel the moments that change what they do:
 *
 * <ul>
 *   <li>{@link Cue#ENDGAME}: 60 s left. G410: NECTAR may go into the FLOWER scoring volume only from now on.</li>
 *   <li>{@link Cue#PARK}: {@link Config#parkWarnSec} left. Leave for the PARK spot (5 points, counts toward SWARM).</li>
 * </ul>
 *
 * <p>The clock is only as good as when START was pressed: if the drivers start late, every cue is late by the same
 * amount. It never moves the robot and never blocks a shot; it is advice.
 */
public final class MatchClock {
    public enum Cue {
        ENDGAME(2), PARK(3);

        /** Rumble blips the OpMode plays for this cue. */
        public final int blips;

        Cue(int blips) { this.blips = blips; }
    }

    public static final class Config {
        public double teleopSec = 120;
        /** G410 window: NECTAR into FLOWERS only in the last 60 s. */
        public double endgameSec = 60;
        /** Seconds left when the "go park" cue fires. Measure the drive to the PARK spot and add a margin. */
        public double parkWarnSec = 15;
        public boolean enabled = true;
    }

    private final Config c;
    private double startSec = Double.NaN;
    private boolean endgameDone, parkDone;

    public MatchClock(Config c) { this.c = c; }

    public Config config() { return c; }

    public void start(double nowSec) { startSec = nowSec; endgameDone = false; parkDone = false; }

    public boolean started() { return Double.isFinite(startSec); }

    /** Seconds of TeleOp left (never below 0); NaN before START. */
    public double remaining(double nowSec) {
        if (!started()) return Double.NaN;
        return Math.max(0, c.teleopSec - (nowSec - startSec));
    }

    /** The cue crossed since the last call, or null. If several were crossed at once (a long stall), only the latest plays. */
    public Cue update(double nowSec) {
        if (!c.enabled || !started()) return null;
        double left = remaining(nowSec);
        Cue fired = null;
        if (!endgameDone && left <= c.endgameSec) { endgameDone = true; fired = Cue.ENDGAME; }
        if (!parkDone && left <= c.parkWarnSec) { parkDone = true; fired = Cue.PARK; }
        return fired;
    }

    /** One telemetry line: "1:23 left" plus what that part of the match means. */
    public String describe(double nowSec) {
        if (!started()) return "starts at START";
        double left = remaining(nowSec);
        int s = (int) Math.ceil(left);
        String t = String.format(Locale.US, "%d:%02d left", s / 60, s % 60);
        if (left <= 0) return t + " | match over";
        if (left <= c.parkWarnSec) return t + " | GO PARK (5 pts + SWARM)";
        if (left <= c.endgameSec) return t + " | ENDGAME: NECTAR into FLOWERS allowed";
        return t;
    }
}
