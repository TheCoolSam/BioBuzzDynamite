package org.firstinspires.ftc.teamcode.turret.feedback;

/**
 * Speed from successive angles using the MEASURED time between samples (never an assumed loop time), with a
 * first-order filter. Pure logic.
 */
final class AngleFilter {
    private final double tauSec;
    private double lastAngle = Double.NaN, lastSec = Double.NaN, velocity;

    AngleFilter(double tauSec) { this.tauSec = tauSec; }

    /** @return filtered velocity, deg/s (0 for the first sample) */
    double update(double angleDeg, double nowSec) {
        if (Double.isFinite(lastAngle) && Double.isFinite(lastSec) && nowSec - lastSec > 1e-4) {
            double dt = nowSec - lastSec;
            double raw = (angleDeg - lastAngle) / dt;
            velocity += Math.min(1, dt / tauSec) * (raw - velocity);
        } else velocity = 0;
        lastAngle = angleDeg;
        lastSec = nowSec;
        return velocity;
    }

    void reset() { lastAngle = lastSec = Double.NaN; velocity = 0; }

    double lastSec() { return lastSec; }
}
