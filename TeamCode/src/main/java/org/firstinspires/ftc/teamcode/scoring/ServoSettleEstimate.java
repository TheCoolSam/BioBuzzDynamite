package org.firstinspires.ftc.teamcode.scoring;

/**
 * "Has this servo had time to get there?" for a servo without position feedback (the hood). Pure logic. A move of
 * the full 0..1 range takes {@link #fullRangeSec}; smaller moves proportionally less, plus a fixed extra. A new
 * command before the old one finished restarts the wait from the larger remaining distance, so it is never
 * optimistic. Readiness is ESTIMATED and is labelled so.
 */
public final class ServoSettleEstimate {
    public double fullRangeSec, extraSec;
    private double commanded = Double.NaN, readyAt = Double.NEGATIVE_INFINITY;

    public ServoSettleEstimate(double fullRangeSec, double extraSec) { this.fullRangeSec = fullRangeSec; this.extraSec = extraSec; }

    /** Call with every command. Returns the position (unchanged). */
    public double command(double position, double nowSec) {
        if (!Double.isFinite(position)) return position;
        if (Double.isNaN(commanded)) readyAt = nowSec + fullRangeSec + extraSec;
        else if (Math.abs(position - commanded) > 1e-4) {
            double remaining = Math.max(0, readyAt - nowSec);
            readyAt = nowSec + Math.max(remaining, extraSec + fullRangeSec * Math.abs(position - commanded));
        }
        commanded = position;
        return position;
    }

    public boolean ready(double nowSec) { return Double.isFinite(commanded) && nowSec >= readyAt; }

    public double commanded() { return commanded; }
}
