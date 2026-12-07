package org.firstinspires.ftc.teamcode.turret.feedback;

import java.util.Locale;

/**
 * Diagnostics when two feedback sources are installed (e.g. AndyMark encoder AND Axon 4th wire). The controller
 * still uses only the configured primary; this only raises a WARNING (then a FAULT if it persists) when they
 * disagree, so a slipping gear or a miscount is noticed instead of silently corrupting the angle. Pure logic.
 */
public final class FeedbackCrossCheck {
    public final double warnDeg, faultDeg, faultSec;
    private double since = Double.NaN;
    private String status = "";
    private boolean fault;

    public FeedbackCrossCheck(double warnDeg, double faultDeg, double faultSec) {
        this.warnDeg = warnDeg;
        this.faultDeg = faultDeg;
        this.faultSec = faultSec;
    }

    /** @return true while the primary should be treated as faulted because of the disagreement. */
    public boolean update(TurretMeasurement primary, TurretMeasurement secondary, double nowSec) {
        if (primary == null || secondary == null || !primary.usable() || !secondary.usable()) { since = Double.NaN; status = "not compared"; return fault; }
        double d = primary.angleDeg - secondary.angleDeg;
        if (Math.abs(d) > faultDeg) {
            if (Double.isNaN(since)) since = nowSec;
            if (nowSec - since >= faultSec) fault = true;
        } else since = Double.NaN;
        status = String.format(Locale.US, "%s vs %s: %+.1f deg%s", primary.source, secondary.source, d,
                fault ? " FAULT (re-reference both)" : Math.abs(d) > warnDeg ? " WARNING" : " ok");
        return fault;
    }

    /** After both are re-referenced. */
    public void clear() { fault = false; since = Double.NaN; }

    public boolean faulted() { return fault; }

    public String describe() { return status; }
}
