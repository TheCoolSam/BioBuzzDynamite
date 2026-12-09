package org.firstinspires.ftc.teamcode.turret;

import java.util.Locale;

/**
 * Measured turret angle from an analog sensor: the Axon MAX MK2 4th wire (positional pinion) or the AndyMark HexBore
 * absolute encoder on the turret (CR pinion). Pure logic: feed it the volts the hub read and the time they were read.
 *
 * <p>In Servo Mode the servo turns less than one turn over its whole command range, so a reading inside the
 * calibrated table is ABSOLUTE: no counting turns, no "first reading is zero", and power cycles are safe. (The
 * older {@link MultiTurnServoFeedback} counts turns from its first reading; that is only right if the turret is
 * centred at every INIT, so it is not used for the positional pinion.)
 *
 * <p>Health, checked every reading:
 * <ul>
 *   <li>DISCONNECTED: volts at a rail (wire off or shorted) or not a number.</li>
 *   <li>OUT OF RANGE: volts outside the calibrated table (plus a small margin).</li>
 *   <li>JUMP: angle changed faster than the servo can turn the turret: a bad reading.</li>
 *   <li>STALE: no new reading for {@link #STALE_SEC}.</li>
 *   <li>NOT FOLLOWING: the command has been away from the measured angle for {@link #FOLLOW_SEC} (jammed,
 *       servo unpowered, or the calibration no longer matches).</li>
 * </ul>
 * A fault clears only after {@link #RECOVER_READINGS} healthy readings in a row, so one good sample does not
 * re-enable the turret.
 */
public final class PositionalTurretFeedback {
    public static final double RAIL_VOLTS = 0.02, TABLE_MARGIN_VOLTS = 0.05;
    /** Turret deg/s no real move can exceed (Axon MAX MK2 ~0.115 s/60 deg unloaded at the servo, slower at the turret). */
    public static final double MAX_PLAUSIBLE_DEG_PER_SEC = 900;
    public static final double STALE_SEC = 0.25, FOLLOW_SEC = 1.2, FOLLOW_TOL_DEG = 6;
    public static final int RECOVER_READINGS = 5;

    public enum Health { OK, NO_READING, DISCONNECTED, OUT_OF_RANGE, JUMP, STALE, NOT_FOLLOWING, UNCALIBRATED }

    private final TurretAngleMap cal;
    private final double adcMaxVolts;
    private double angle = Double.NaN, velocity, lastSec = Double.NaN, volts = Double.NaN;
    private double commandDeg = Double.NaN, awaySince = Double.NaN;
    private Health health = Health.NO_READING, latched = Health.NO_READING;
    private int good;

    public PositionalTurretFeedback(TurretAngleMap cal, double adcMaxVolts) {
        this.cal = cal;
        this.adcMaxVolts = adcMaxVolts;
        if (cal == null || !cal.usable()) latched = health = Health.UNCALIBRATED;
    }

    /** What the turret was last told (turret degrees), for the NOT FOLLOWING check. NaN = no command. */
    public void commanded(double deg) { commandDeg = deg; }

    /** One reading. */
    public void update(double readVolts, double nowSec) {
        if (latched == Health.UNCALIBRATED) return;
        Health h = check(readVolts, nowSec);
        volts = readVolts;
        if (h == Health.OK) {
            if (++good >= RECOVER_READINGS || latched == Health.OK) latched = Health.OK;
        } else {
            good = 0;
            latched = h;
        }
        health = h;
    }

    private Health check(double v, double now) {
        if (!Double.isFinite(v) || !Double.isFinite(now)) return Health.DISCONNECTED;
        if (v <= RAIL_VOLTS || v >= adcMaxVolts - RAIL_VOLTS) return Health.DISCONNECTED;
        double lo = cal.minVolts(), hi = cal.maxVolts();
        double a = cal.angleAtVolts(Math.max(lo, Math.min(hi, v)));
        if (v < lo - TABLE_MARGIN_VOLTS || v > hi + TABLE_MARGIN_VOLTS || !Double.isFinite(a)) return Health.OUT_OF_RANGE;
        double dt = now - lastSec;
        Health h = Health.OK;
        if (Double.isFinite(angle) && Double.isFinite(lastSec)) {
            if (dt > STALE_SEC) h = Health.STALE;
            else if (dt > 0 && Math.abs(a - angle) > MAX_PLAUSIBLE_DEG_PER_SEC * dt + 3) h = Health.JUMP;
            if (dt > 1e-4) velocity += Math.min(1, dt / 0.05) * ((a - angle) / dt - velocity);   // ~50 ms filter, measured dt
        } else velocity = 0;
        angle = a;
        lastSec = now;
        if (h != Health.OK) return h;
        // Commanded somewhere it does not go.
        if (Double.isFinite(commandDeg) && Math.abs(commandDeg - a) > FOLLOW_TOL_DEG) {
            if (Double.isNaN(awaySince)) awaySince = now;
            if (now - awaySince > FOLLOW_SEC && Math.abs(velocity) < 5) return Health.NOT_FOLLOWING;
        } else awaySince = Double.NaN;
        return Health.OK;
    }

    /** Call when no reading came this loop: marks STALE once too long has passed. */
    public void noReading(double nowSec) {
        if (latched == Health.UNCALIBRATED) return;
        if (Double.isFinite(lastSec) && nowSec - lastSec > STALE_SEC) { latched = health = Health.STALE; good = 0; }
    }

    /** True when the angle can be trusted for control. */
    public boolean ok() { return latched == Health.OK; }

    /** Measured turret angle, degrees, + = left (CCW from above). NaN unless {@link #ok()}. */
    public double angleDeg() { return ok() ? angle : Double.NaN; }

    /** Last angle computed, even while faulted (telemetry only). */
    public double rawAngleDeg() { return angle; }

    /** Turret deg/s from successive readings and their real time stamps. */
    public double velocityDegPerSec() { return ok() ? velocity : Double.NaN; }

    public double volts() { return volts; }

    public Health health() { return latched; }

    public String describe() {
        return String.format(Locale.US, "%s | %.3f V -> %s", latched, volts,
                Double.isFinite(angle) ? String.format(Locale.US, "%.1f deg, %.0f deg/s", angle, velocity) : "no angle");
    }
}
