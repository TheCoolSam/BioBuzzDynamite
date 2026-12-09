package org.firstinspires.ftc.teamcode.robot;

import java.util.Locale;

/**
 * What the driver feels and reads (R02). Pure logic.
 *
 * <p><b>Rumble cues</b>, rate limited (per cue and overall), highest priority first. A cue only says what the robot
 * KNOWS: "release evidence" means the ball probably left (stage cleared / rpm dip), never "scored".
 *
 * <p><b>Hints</b>: every shot blocker gets a one-line "how to recover", so the driver never has to decode telemetry.
 */
public final class DriverFeedback {
    /** Priority order (lowest ordinal wins when several fire together). */
    public enum Cue {
        FAULT(3, 0.0), JAM(3, 0.0), VISION_LOST(2, 2.0), APPROACHING_LIMIT(1, 1.5), REACQUIRED(1, 1.0), READY(1, 0.6), RELEASE_EVIDENCE(1, 0.3);

        /** Number of blips (the OpMode maps this to rumbleBlips). */
        public final int blips;
        /** Minimum seconds between two of this cue. */
        public final double minIntervalSec;

        Cue(int blips, double minIntervalSec) { this.blips = blips; this.minIntervalSec = minIntervalSec; }
    }

    public static final class Rumble {
        /** No two rumbles closer than this, whatever the cue. */
        public double globalMinSec = 0.25;
        public boolean enabled = true;
        private final double[] last = new double[Cue.values().length];
        private double lastAny = Double.NEGATIVE_INFINITY;

        public Rumble() { java.util.Arrays.fill(last, Double.NEGATIVE_INFINITY); }

        /** @param fired which cues happened this loop; returns the one to play now, or null. */
        public Cue pick(boolean[] fired, double nowSec) {
            if (!enabled || nowSec - lastAny < globalMinSec) return null;
            for (Cue c : Cue.values()) {
                if (!fired[c.ordinal()]) continue;
                if (c.minIntervalSec > 0 && nowSec - last[c.ordinal()] < c.minIntervalSec) continue;
                // FAULT/JAM have no own interval but still only buzz on a new event (the caller fires them on edges).
                last[c.ordinal()] = nowSec;
                lastAny = nowSec;
                return c;
            }
            return null;
        }
    }

    /** Edge helper: true only when the condition becomes true. */
    public static final class Edge {
        private boolean was;
        public boolean rise(boolean now) { boolean r = now && !was; was = now; return r; }
    }

    private DriverFeedback() { }

    /** A short "how to recover" for a shot blocker or fault text. Unknown text gets a generic hint. */
    public static String hint(String why) {
        if (why == null || why.isEmpty()) return "";
        String w = why.toLowerCase(Locale.US);
        if (w.contains("e-stop") || w.contains("emergency")) return "driver 2 Share releases the emergency stop";
        if (w.contains("jam")) return "let go of shoot/intake to reset; L2 backs the balls out";
        if (w.contains("no ball") || w.contains("possession")) return "collect a ball (R2); without a colour sensor use Square for a manual shot";
        if (w.contains("type unknown") || w.contains("not identified")) return "D-pad right picks the ball type, or Square for a manual shot";
        if (w.contains("encoder frozen")) return "flywheel encoder cable? Square still fires at a timed speed only if allowed";
        if (w.contains("flywheel")) return "keep holding: spinning up (Triangle pre-spins)";
        if (w.contains("compression not calibrated")) return "run Setup 5 (compression); Square = manual shot now";
        if (w.contains("hood not calibrated")) return "run Setup 5 (hood/servos); Square = manual shot now";
        if (w.contains("compression") || w.contains("hood")) return "keep holding: servo settling";
        if (w.contains("tipping") || w.contains("orientation") || w.contains("conflict")) return "HIVE moving: wait for a fresh view of the tags";
        if (w.contains("unwind") || w.contains("limit") || w.contains("out of reach") || w.contains("reach")) return "turn the robot toward the HIVE (or hold the assist button)";
        if (w.contains("no target") || w.contains("last seen") || w.contains("vision")) return "face the HIVE tags; Square = manual shot without vision";
        if (w.contains("aim point") || w.contains("setup 6")) return "run Setup 6 (vision); Square = manual shot now";
        if (w.contains("turret angle unknown") || w.contains("not referenced") || w.contains("centre")) return "turret on its mark, then Create + D-pad left";
        if (w.contains("turret")) return "driver 2: Triangle for manual turret, or Share twice to reset a stall";
        if (w.contains("alliance")) return "pick the alliance in INIT (Square BLUE / Circle RED)";
        if (w.contains("moving") || w.contains("speed")) return "slow down or stop to shoot";
        if (w.contains("ball path") || w.contains("feeder")) return "check the feeder/transfer wiring and Setup 7 architecture";
        return "see telemetry";
    }
}
