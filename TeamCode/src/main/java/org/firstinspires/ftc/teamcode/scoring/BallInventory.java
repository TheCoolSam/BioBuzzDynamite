package org.firstinspires.ftc.teamcode.scoring;

import java.util.Locale;

/**
 * How many balls the robot holds, with its uncertainty (R03). Pure logic.
 *
 * <p>There is no sensor at the intake mouth, so collecting makes the count UNKNOWN (not "+1"). What IS known:
 * the auto preload count (the team loads it), a driver reconciliation, a ball at the stage sensor (at least 1), and
 * a release with evidence (one fewer, never below 0). The count is a range [min, max]; "known" means min == max.
 * Possession evidence for an automatic shot = a staged ball, or a known count above 0.
 */
public final class BallInventory {
    /** Most balls the robot can physically hold (Setup 7 / team input). NaN-like -1 = not set. */
    public int capacity = -1;
    private int min, max;
    private boolean known;
    private String lastChange = "start: unknown";

    public BallInventory() { setUnknown("start"); }

    /** Auto INIT / driver: exactly this many are in the robot now. */
    public void setKnown(int count, String why) {
        min = max = Math.max(0, count);
        known = true;
        lastChange = why + ": " + min;
    }

    public void setUnknown(String why) {
        min = 0;
        max = capacity > 0 ? capacity : Integer.MAX_VALUE;
        known = false;
        lastChange = why + ": unknown";
    }

    /** Intake ran forward with no counting sensor: the upper bound is open again. */
    public void collected() {
        if (known && min == max) lastChange = "collecting: at least " + min;
        max = capacity > 0 ? capacity : Integer.MAX_VALUE;
        known = false;
    }

    /** Everything was pushed out (eject held long enough): empty is a guess, so only the lower bound drops. */
    public void ejected() { min = 0; known = false; lastChange = "ejected: unknown"; }

    /** The stage sensor sees a ball. */
    public void stageSeesBall() { if (min < 1) min = 1; if (max < min) max = min; if (min == max) known = true; }

    /** A release WITH evidence. */
    public void released() {
        min = Math.max(0, min - 1);
        if (max != Integer.MAX_VALUE) max = Math.max(0, max - 1);
        known = min == max;
        lastChange = "released";
    }

    /**
     * The intake dip counter saw a ball come in. Never above {@code limit}: a dip at the limit is not a ball inside
     * (it bounced off or was pushed away) and is refused. Returns true if the count went up.
     */
    public boolean entered(int limit) {
        int cap = limit > 0 ? limit : Integer.MAX_VALUE;
        if (capacity > 0) cap = Math.min(cap, capacity);
        if (min >= cap) { lastChange = "dip at the " + cap + "-ball limit: not counted"; return false; }
        min++;
        if (known) max = min; else if (max < min) max = min;
        known = min == max;
        lastChange = "ball in (dip): " + (known ? String.valueOf(min) : "at least " + min);
        return true;
    }

    /** -1 when not exactly known. */
    public int knownCount() { return known ? min : -1; }

    public int min() { return min; }

    public boolean possessionEvidence(boolean ballAtStage) { return ballAtStage || known && min > 0; }

    public String describe() {
        if (known) return String.format(Locale.US, "%d ball%s (known)", min, min == 1 ? "" : "s");
        return max == Integer.MAX_VALUE ? String.format(Locale.US, "%d+ (unknown)", min) : String.format(Locale.US, "%d..%d (unknown)", min, max);
    }

    public String lastChange() { return lastChange; }
}
