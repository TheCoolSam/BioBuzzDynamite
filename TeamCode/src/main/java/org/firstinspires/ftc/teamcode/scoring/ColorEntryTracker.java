package org.firstinspires.ftc.teamcode.scoring;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;

/**
 * Turns per-loop colour-sensor readings into one clean "a ball arrived, it is X" event. Pure logic.
 *
 * <p>A ball counts once it has been present for {@link #minPresentSec} and at least {@link #minVotes}
 * readings agreed on its type (majority). {@link #entry()} then stays true until the ball has left for
 * {@link #clearSec}, so the coordinator sees one rising edge per ball. A ball that is present but never
 * classified is reported as an entry with a null type after {@link #maxDecideSec}, so the driver is told
 * instead of the ball being silently ignored.
 */
public final class ColorEntryTracker {
    public final double minPresentSec, clearSec, maxDecideSec;
    public final int minVotes;

    private boolean inBall, decided;
    private double presentSince = Double.NaN, absentSince = Double.NaN;
    private int pollenVotes, nectarVotes;
    private BallType type;
    private int count;

    public ColorEntryTracker(double minPresentSec, double clearSec, int minVotes, double maxDecideSec) {
        if (!(minPresentSec >= 0) || !(clearSec > 0) || minVotes < 1 || !(maxDecideSec > minPresentSec))
            throw new IllegalArgumentException("Positive timing and votes required");
        this.minPresentSec = minPresentSec; this.clearSec = clearSec; this.minVotes = minVotes; this.maxDecideSec = maxDecideSec;
    }

    public static ColorEntryTracker defaults() { return new ColorEntryTracker(0.02, 0.08, 3, 0.4); }

    /** One loop: whether a ball is in front of the sensor, and the classifier's answer for this reading. */
    public void update(double now, boolean present, BallType reading) {
        if (present) {
            absentSince = Double.NaN;
            if (!inBall) { inBall = true; decided = false; presentSince = now; pollenVotes = 0; nectarVotes = 0; type = null; }
            if (!decided) {
                if (reading == BallType.POLLEN) pollenVotes++;
                else if (reading == BallType.NECTAR) nectarVotes++;
                boolean longEnough = now - presentSince >= minPresentSec;
                if (longEnough && Math.max(pollenVotes, nectarVotes) >= minVotes) {
                    decided = true; count++;
                    type = pollenVotes >= nectarVotes ? BallType.POLLEN : BallType.NECTAR;
                } else if (now - presentSince >= maxDecideSec) {
                    decided = true; count++;
                    type = pollenVotes == nectarVotes ? null : (pollenVotes > nectarVotes ? BallType.POLLEN : BallType.NECTAR);
                }
            }
        } else if (inBall) {
            if (Double.isNaN(absentSince)) absentSince = now;
            if (now - absentSince >= clearSec) {
                // A short blip that never got decided still counts as one ball if it was seen at all.
                inBall = false; decided = false; type = null; presentSince = Double.NaN;
            }
        }
    }

    /** True from the moment a ball is decided until it has left the sensor. */
    public boolean entry() { return inBall && decided; }

    /** The decided type of the current ball (null = present but not recognised). */
    public BallType type() { return entry() ? type : null; }

    /** Balls counted since construction. */
    public int count() { return count; }
}
