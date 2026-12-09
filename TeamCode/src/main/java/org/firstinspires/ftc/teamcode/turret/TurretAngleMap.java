package org.firstinspires.ftc.teamcode.turret;

/**
 * Turns a measured analog voltage into a turret angle. Implemented by the Axon 4th-wire table
 * ({@link TurretFeedbackCalibration}, positional pinion) and by the AndyMark encoder calibration
 * ({@link EncoderTurretCalibration}, CR pinion), so both share one set of health checks ({@link PositionalTurretFeedback}).
 */
public interface TurretAngleMap {
    /** Calibration complete and self-consistent. */
    boolean usable();

    /** Lowest and highest volts seen at the turret's physical ends. Outside them (plus a margin) the reading is bad. */
    double minVolts();

    double maxVolts();

    /** Turret angle, degrees, + = left (CCW from above), 0 = straight ahead. NaN if it cannot be computed. */
    double angleAtVolts(double volts);
}
