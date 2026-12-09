package org.firstinspires.ftc.teamcode.scoring;

import java.util.Locale;

/**
 * Shooting while moving, using the MEASURED turret angle. Pure logic. Robot frame: X forward, Y left; + angles = left.
 *
 * <p>The ball leaves with the muzzle's velocity added: robot translation plus the spin of the robot and the turret
 * acting at the muzzle's lever arm. During the release delay and the flight time the target appears to move by
 * -(muzzle velocity) x time, so the shot is aimed at that "virtual target" instead: a sideways offset becomes an aim
 * angle, an along-the-line component becomes a shorter or longer effective distance for the shot map.
 *
 * <p>Limits: the flight time comes from a calibrated ball speed (NaN = not calibrated: moving compensation off), and
 * nothing is extrapolated: above {@link Config#maxValidatedSpeedInPerSec} the shot is refused ("too fast for a
 * validated shot") instead of guessed.
 */
public final class MovingShot {
    public static final class Config {
        /** Average horizontal ball speed over the flight, in/s (shot log / slow-motion video). NaN = not calibrated. */
        public double ballSpeedInPerSec = Double.NaN;
        /** Feeder start to ball leaving the wheel, s (shot log release_delay). */
        public double releaseDelaySec = 0;
        /** Muzzle position in front of the turret pivot, inches. */
        public double muzzleForwardIn = 0;
        /** 0 = off, 1 = full compensation. */
        public double scale = 1;
        /** Fastest robot speed at which moving shots have been tested and hit. Faster = refused. */
        public double maxValidatedSpeedInPerSec = 15, maxValidatedYawDegPerSec = 45;
    }

    public static final class Result {
        public double aimLeftDeg, distanceIn = Double.NaN;
        public boolean allowed = true;
        public String why = "";
        public String describe() { return allowed ? String.format(Locale.US, "lead %+.1f deg, eff %.0f in", aimLeftDeg, distanceIn) : why; }
    }

    private MovingShot() { }

    /**
     * @param vForward  robot speed along its front, in/s;  vLeft: to its left
     * @param yawDegPerSec robot turn rate (+ left); turretVelDegPerSec turret rate relative to the robot
     * @param turretDeg measured turret angle; distanceIn horizontal pivot-to-target distance
     */
    public static Result solve(Config c, double vForward, double vLeft, double yawDegPerSec, double turretDeg, double turretVelDegPerSec,
                               double distanceIn, double pivotForwardIn, double pivotLeftIn) {
        Result r = new Result();
        r.distanceIn = distanceIn;
        double speed = Math.hypot(vForward, vLeft);
        if (!Double.isFinite(speed) || !Double.isFinite(turretDeg) || !Double.isFinite(distanceIn)) { r.allowed = speed < 1; r.why = "no motion data"; return r; }
        if (speed > c.maxValidatedSpeedInPerSec || Math.abs(yawDegPerSec) > c.maxValidatedYawDegPerSec) {
            r.allowed = false;
            r.why = String.format(Locale.US, "moving too fast for a validated shot (%.0f in/s, %.0f deg/s)", speed, yawDegPerSec);
            return r;
        }
        if (!(c.ballSpeedInPerSec > 0) || c.scale <= 0) {
            r.allowed = speed < 3 && Math.abs(yawDegPerSec) < 10;
            if (!r.allowed) r.why = "moving-shot ball speed not calibrated: stop to shoot";
            return r;
        }
        double a = Math.toRadians(turretDeg), w = Math.toRadians(yawDegPerSec), wt = Math.toRadians(yawDegPerSec + turretVelDegPerSec);
        // Muzzle velocity in the robot frame: translation + robot spin at the pivot + total spin at the muzzle arm.
        double px = pivotForwardIn, py = pivotLeftIn, mx = c.muzzleForwardIn * Math.cos(a), my = c.muzzleForwardIn * Math.sin(a);
        double vx = vForward - w * py - wt * my, vy = vLeft + w * px + wt * mx;
        double time = c.releaseDelaySec + distanceIn / c.ballSpeedInPerSec;
        // Target along the turret direction at distanceIn; virtual target = target - v * time.
        double tx = distanceIn * Math.cos(a) - c.scale * vx * time, ty = distanceIn * Math.sin(a) - c.scale * vy * time;
        r.aimLeftDeg = Math.toDegrees(Math.atan2(ty, tx)) - turretDeg;
        r.aimLeftDeg -= 360 * Math.round(r.aimLeftDeg / 360);
        r.distanceIn = Math.hypot(tx, ty);
        return r;
    }
}
