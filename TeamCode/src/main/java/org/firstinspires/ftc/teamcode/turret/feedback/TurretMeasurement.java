package org.firstinspires.ftc.teamcode.turret.feedback;

import java.util.Locale;

/**
 * One turret reading, the same shape for every feedback backend. Pure data. Degrees, + = LEFT (CCW seen from above),
 * 0 = turret pointing at the robot's front.
 *
 * <p>The controller and the aiming code only ever see this: they never know which sensor produced it.
 */
public final class TurretMeasurement {
    /** Where the reading came from. */
    public enum Source { NONE, ANDYMARK_ABSOLUTE, ANDYMARK_QUADRATURE, ANDYMARK_ABSOLUTE_PLUS_QUADRATURE, AXON_CR_ANALOG, AXON_POSITIONAL }

    public final Source source;
    /** Measured turret angle, deg. NaN unless {@link #valid}. */
    public final double angleDeg;
    /** Measured turret speed, deg/s (filtered, from measured sample spacing). NaN unless {@link #valid}. */
    public final double velocityDegPerSec;
    /** When the reading was taken, seconds on the caller's clock. */
    public final double timeSec;
    /** The reading is healthy right now. */
    public final boolean valid;
    /** The angle is tied to the real turret zero (absolute sensor, or a confirmed centre mark). */
    public final boolean referenced;
    /** Why it is not valid ("" when valid). Latched faults stay here until the backend is re-referenced. */
    public final String fault;

    public TurretMeasurement(Source source, double angleDeg, double velocityDegPerSec, double timeSec, boolean valid, boolean referenced, String fault) {
        this.source = source;
        this.valid = valid && Double.isFinite(angleDeg) && Double.isFinite(velocityDegPerSec);
        this.angleDeg = this.valid ? angleDeg : Double.NaN;
        this.velocityDegPerSec = this.valid ? velocityDegPerSec : Double.NaN;
        this.timeSec = timeSec;
        this.referenced = referenced;
        this.fault = fault == null ? "" : fault;
    }

    public static TurretMeasurement invalid(Source source, double timeSec, boolean referenced, String fault) {
        return new TurretMeasurement(source, Double.NaN, Double.NaN, timeSec, false, referenced, fault);
    }

    /** Valid AND referenced: the only state in which the turret may be driven or aimed by angle. */
    public boolean usable() { return valid && referenced; }

    public String describe() {
        if (!valid) return String.format(Locale.US, "%s: %s", source, fault.isEmpty() ? "no reading" : fault);
        return String.format(Locale.US, "%s: %.1f deg, %.0f deg/s%s", source, angleDeg, velocityDegPerSec, referenced ? "" : " (NOT REFERENCED: confirm centre)");
    }
}
