package org.firstinspires.ftc.teamcode.scoring;

/**
 * Shooting while driving: the ball keeps the robot's speed, so aim off to the other side and shoot as if the
 * target were nearer or farther. Pure logic.
 */
public final class MovingLead {
    /** Rough speed of the ball over the ground, in/s. The lead scale tunes out the error. */
    public static final double BALL_SPEED = 200;

    /** Aim this far LEFT of the target, degrees. */
    public final double leftDeg;
    /** Multiply the real distance by this before looking up the shot. */
    public final double rangeScale;

    private MovingLead(double leftDeg, double rangeScale) { this.leftDeg = leftDeg; this.rangeScale = rangeScale; }

    /**
     * @param forward    robot speed along its own front, in/s
     * @param left       robot speed to its own left, in/s
     * @param turretDeg  where the turret points, degrees right of the robot's front
     * @param scale      0 = off, 1 = normal
     */
    public static MovingLead of(double forward, double left, double turretDeg, double scale) {
        double a = Math.toRadians(turretDeg);
        double toward = forward * Math.cos(a) - left * Math.sin(a);
        double right = -left * Math.cos(a) - forward * Math.sin(a);
        double lead = Math.toDegrees(Math.atan(scale * right / BALL_SPEED)), range = 1 - scale * toward / BALL_SPEED;
        if (!Double.isFinite(lead) || !Double.isFinite(range)) return new MovingLead(0, 1);
        return new MovingLead(Math.max(-20, Math.min(20, lead)), Math.max(0.6, Math.min(1.4, range)));
    }
}
