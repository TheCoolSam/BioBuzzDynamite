package org.firstinspires.ftc.teamcode.match;

/**
 * Set only by "Tune: Everything" while it runs the match TeleOp to learn the moving-shot lead, and cleared when that
 * step ends. Nothing is saved from here: with it clear (always, in a match) the TeleOp uses its saved settings.
 */
public final class TuneSession {
    private static volatile boolean movingShots;
    private static volatile double maxSpeedInPerSec = Double.NaN;

    private TuneSession() { }

    /** Moving shots on for this run only, up to this speed (in/s). */
    public static void learnMovingShots(double maxSpeed) { movingShots = true; maxSpeedInPerSec = maxSpeed; }

    public static void clear() { movingShots = false; maxSpeedInPerSec = Double.NaN; }

    public static boolean movingShots() { return movingShots; }

    public static double maxSpeedInPerSec() { return maxSpeedInPerSec; }
}
