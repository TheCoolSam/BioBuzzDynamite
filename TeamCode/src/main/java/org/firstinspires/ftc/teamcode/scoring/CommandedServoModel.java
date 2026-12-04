package org.firstinspires.ftc.teamcode.scoring;

/**
 * Estimates where a positional servo is when it has no feedback wire: it moves from where it was toward the
 * last command at a known rate (servo units per second). Pure logic.
 *
 * <p>Use a rate a little slower than the real servo, so the estimate never says "arrived" too early.
 * Until the first command the position is unknown (NaN).
 */
public final class CommandedServoModel {
    public final double unitsPerSec;
    private double position = Double.NaN, target = Double.NaN, velocity, lastSec = Double.NaN;

    public CommandedServoModel(double unitsPerSec) {
        if (!(unitsPerSec > 0)) throw new IllegalArgumentException("Positive servo rate required");
        this.unitsPerSec = unitsPerSec;
    }

    /** The servo was just told to go here. */
    public void command(double servoPosition) {
        if (!Double.isFinite(servoPosition)) return;
        if (Double.isNaN(position)) position = servoPosition;   // power-up: assume the servo snaps there
        target = servoPosition;
    }

    /** Advance the estimate to time now. */
    public void update(double now) {
        if (Double.isNaN(lastSec) || Double.isNaN(position)) { lastSec = now; velocity = 0; return; }
        double dt = Math.max(0, Math.min(0.2, now - lastSec));
        lastSec = now;
        double err = target - position, step = unitsPerSec * dt;
        if (Math.abs(err) <= step) { position = target; velocity = 0; }
        else { position += Math.signum(err) * step; velocity = Math.signum(err) * unitsPerSec; }
    }

    public double position() { return position; }
    /** Units per second (0 once arrived). */
    public double velocity() { return velocity; }
    public boolean arrived() { return Double.isFinite(position) && position == target; }
}
