package org.firstinspires.ftc.teamcode.turret;

/**
 * Turret angle from the turret servo's own position feedback (Axon 4th wire) through the pinion.
 * Pure logic.
 *
 * <p>The servo turns {@code ratio} times per turret turn (80T pinion on the 200T gear: 2.5), so its
 * single-turn reading repeats every 1/ratio of a turret turn. This counts the servo's turns from the first
 * reading, which is taken as turret ZERO: <b>the turret must be centred when the OpMode initialises</b>.
 * The counting is reliable because the servo moves far less than half a turn between loops (about
 * 10 degrees at full speed). Any jump larger than {@link #maxStepTurns} (a dropped wire, a skipped loop
 * while the turret was moving, a bad reading) latches a fault until the next INIT, so the turret stops
 * instead of aiming at a wrong angle.
 */
public final class MultiTurnServoFeedback {
    public final double ratio, maxStepTurns;
    private double previous = Double.NaN, servoTurns;
    private String fault = "";

    public MultiTurnServoFeedback(double servoTurnsPerTurretTurn, double maxStepTurns) {
        if (!(servoTurnsPerTurretTurn >= 1) || !(maxStepTurns > 0 && maxStepTurns < 0.5))
            throw new IllegalArgumentException("Gear ratio >= 1 and a max step below half a servo turn required");
        this.ratio = servoTurnsPerTurretTurn; this.maxStepTurns = maxStepTurns;
    }

    /**
     * One reading of the servo's single-turn position, 0..1 (NaN = no reading). Returns the turret position
     * in turns, wrapped to 0..1 (0 = where it was at INIT), or NaN while faulted.
     */
    public double update(double servoSingleTurn) {
        if (!fault.isEmpty()) return Double.NaN;
        if (!Double.isFinite(servoSingleTurn) || servoSingleTurn < 0 || servoSingleTurn >= 1) {
            fault = "SERVO FEEDBACK READING INVALID: RE-CENTRE TURRET AND RE-INIT";
            return Double.NaN;
        }
        if (Double.isNaN(previous)) { previous = servoSingleTurn; servoTurns = 0; return 0; }
        double step = servoSingleTurn - previous;
        step -= Math.floor(step + 0.5);          // shortest way round the wrap: -0.5..0.5
        if (Math.abs(step) > maxStepTurns) {
            fault = "SERVO FEEDBACK JUMPED: RE-CENTRE TURRET AND RE-INIT";
            return Double.NaN;
        }
        previous = servoSingleTurn;
        servoTurns += step;
        double t = servoTurns / ratio;
        return t - Math.floor(t);
    }

    /** Servo turns counted since INIT (signed). */
    public double servoTurns() { return servoTurns; }

    public String fault() { return fault; }
}
