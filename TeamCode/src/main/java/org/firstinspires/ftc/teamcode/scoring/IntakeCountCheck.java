package org.firstinspires.ftc.teamcode.scoring;

/**
 * Cross-check of the dip count against the colour sensor at the stage. Every ball that reaches the stage came in
 * through the intake or was already inside at the last reset, so new stage arrivals can never exceed
 * {@code (inside at reset, minus the one already at the stage) + balls counted in}. When they do, the dip counter
 * missed a ball: report it so the caller can add it. Pure logic.
 *
 * <p>An "arrival" is the sensor seeing a ball after it saw none for {@link #clearSec}, so a flickering reading on one
 * ball is one arrival.
 */
public final class IntakeCountCheck {
    private static final int OFF = Integer.MAX_VALUE / 4;
    public double clearSec = 0.15;
    private int base = OFF, entries, arrivals, missed;
    private boolean present;
    private double clearSince = Double.NaN;

    /** Start over from a count the caller trusts (start of the match, a driver correction). Negative = unknown: off. */
    public void reset(int knownInside, boolean ballAtStageNow) {
        base = knownInside >= 0 ? Math.max(0, knownInside - (ballAtStageNow ? 1 : 0)) : OFF;
        entries = 0; arrivals = 0;
        present = ballAtStageNow;
        clearSince = Double.NaN;
    }

    public boolean active() { return base != OFF; }

    /** The dip counter counted a ball in. */
    public void entered() { entries++; }

    /**
     * One loop of the stage sensor. Returns true when a ball arrived at the stage that was never counted in (the
     * caller adds it to the count; this check then treats it as counted).
     */
    public boolean stage(double now, boolean ballAtStage) {
        if (!ballAtStage) {
            if (present && Double.isNaN(clearSince)) clearSince = now;
            if (present && now - clearSince >= clearSec) present = false;
            return false;
        }
        clearSince = Double.NaN;
        if (present) return false;
        present = true;
        arrivals++;
        if (base != OFF && arrivals > base + entries) { entries++; missed++; return true; }
        return false;
    }

    public int missed() { return missed; }
}
