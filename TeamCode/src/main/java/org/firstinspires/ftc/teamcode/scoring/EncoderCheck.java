package org.firstinspires.ftc.teamcode.scoring;

/**
 * Notices a motor encoder that is not plugged in (or not counting): the motor is driven but its speed reads 0.
 * Pure logic. Used by the ball counter (Setup 7b), so that without the intake encoder the counter switches itself
 * OFF and the robot simply runs without a ball count.
 *
 * <p>Dead = the motor has been driven at {@link #minPower} or more for {@link #deadSec} in a row (after
 * {@link #spinUpSec} to get going) and the speed never rose above {@link #minSpeed}. Once dead it stays dead for the
 * run. A real stall also reads 0, but turning the counter off is always the safe side: the count becomes "unknown",
 * which never blocks shooting.
 */
public final class EncoderCheck {
    public double minPower = 0.1, spinUpSec = 0.3, deadSec = 1.0, minSpeed = 1.0;

    private double drivenSince = Double.NaN, lastMovingAt = Double.NaN;
    private boolean dead;

    /**
     * One loop.
     * @param power commanded power, -1..1 (sign does not matter)
     * @param speed measured speed (ticks/s), NaN if it could not be read
     * @return true once the encoder is judged missing (stays true)
     */
    public boolean update(double now, double power, double speed) {
        if (dead) return true;
        if (!Double.isFinite(power) || Math.abs(power) < minPower) { drivenSince = Double.NaN; lastMovingAt = Double.NaN; return false; }
        if (Double.isNaN(drivenSince)) drivenSince = now;
        if (Double.isFinite(speed) && Math.abs(speed) > minSpeed) lastMovingAt = now;
        double quietFrom = Double.isFinite(lastMovingAt) ? lastMovingAt : drivenSince + spinUpSec;
        if (now - drivenSince >= spinUpSec && now - quietFrom >= deadSec) dead = true;
        return dead;
    }

    public boolean dead() { return dead; }
}
