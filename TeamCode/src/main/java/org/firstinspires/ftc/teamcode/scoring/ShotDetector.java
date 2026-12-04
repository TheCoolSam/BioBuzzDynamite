package org.firstinspires.ftc.teamcode.scoring;

/**
 * Detects that a ball has gone through the shooter from the flywheel speed dip. Pure logic.
 *
 * <p>Armed when the feeder starts pushing (with the flywheel at speed). A shot is reported when the speed
 * falls more than {@link #dropFraction} below the speed it had when feeding started, within
 * {@link #windowSec}. {@link #exit()} is then true for {@link #pulseSec} (one clean rising edge), and
 * {@link #lastReleaseDelaySec()} is the time from feed start to the dip.
 */
public final class ShotDetector {
    public final double dropFraction, windowSec, pulseSec;

    private boolean armed;
    private double armedAt = Double.NaN, baseRpm = Double.NaN, pulseUntil = Double.NEGATIVE_INFINITY;
    private double lastDelay = Double.NaN;
    private boolean feedingBefore;
    private int shots;

    public ShotDetector(double dropFraction, double windowSec, double pulseSec) {
        if (!(dropFraction > 0 && dropFraction < 0.5) || !(windowSec > 0) || !(pulseSec > 0))
            throw new IllegalArgumentException("Positive drop fraction, window and pulse required");
        this.dropFraction = dropFraction; this.windowSec = windowSec; this.pulseSec = pulseSec;
    }

    public static ShotDetector defaults() { return new ShotDetector(0.04, 0.6, 0.1); }

    /**
     * One loop. feeding = feeder pushing a ball this loop; rpm = measured speed; targetRpm = commanded speed
     * (the detector only arms if the flywheel is within twice the drop fraction of it).
     */
    public void update(double now, boolean feeding, double rpm, double targetRpm) {
        if (feeding && !feedingBefore && !armed && Double.isFinite(rpm) && targetRpm > 0
                && rpm >= targetRpm * (1 - 2 * dropFraction)) {
            armed = true; armedAt = now; baseRpm = rpm;
        }
        feedingBefore = feeding;
        if (armed) {
            if (Double.isFinite(rpm) && rpm < baseRpm * (1 - dropFraction)) {
                armed = false; shots++;
                lastDelay = now - armedAt;
                pulseUntil = now + pulseSec;
            } else if (now - armedAt > windowSec) {
                armed = false;
            }
        }
        lastNow = now;
    }
    private double lastNow = Double.NEGATIVE_INFINITY;

    /** True for a short pulse right after a shot was detected. */
    public boolean exit() { return lastNow < pulseUntil; }

    /** Seconds from feed start to the speed dip, for the most recent detected shot (NaN before the first). */
    public double lastReleaseDelaySec() { return lastDelay; }

    public int shots() { return shots; }

    /** Still waiting for the dip of the shot that was just fed. */
    public boolean armed() { return armed; }
}
