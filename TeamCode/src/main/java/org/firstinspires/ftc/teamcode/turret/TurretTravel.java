package org.firstinspires.ftc.teamcode.turret;

/**
 * Keeps an encoderless turret inside its travel by adding up the moves it was told to make, starting from
 * the centre mark. Pure logic.
 *
 * <p>With a positional servo the sum is the real angle. With a continuous servo it is only an ESTIMATE
 * (speed changes with load and battery), so use a limit well inside the physical one, watch the cables, and
 * call {@link #zero()} with the turret back on its mark whenever the estimate looks off.
 */
public final class TurretTravel {
    public final double limitDeg;
    private double angleDeg;

    public TurretTravel(double limitDeg) {
        if (!(limitDeg > 0 && limitDeg <= 180)) throw new IllegalArgumentException("Turret limit must be 0..180 deg");
        this.limitDeg = limitDeg;
    }

    /** Asks for a turn rate (deg/s, + = right) for dt seconds. Returns the rate allowed: less, or 0, at a limit. */
    public double step(double degPerSec, double dt) {
        if (!Double.isFinite(degPerSec) || !(dt > 0)) return 0;
        double step = Math.min(dt, 0.1);
        double next = Math.max(-limitDeg, Math.min(limitDeg, angleDeg + degPerSec * step));
        double allowed = (next - angleDeg) / step;
        angleDeg = next;
        return allowed;
    }

    /** The turret is on its centre mark right now. */
    public void zero() { angleDeg = 0; }

    public double angleDeg() { return angleDeg; }

    public boolean atLimit() { return Math.abs(angleDeg) >= limitDeg - 1e-9; }
}
