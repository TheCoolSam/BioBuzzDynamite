package org.firstinspires.ftc.teamcode.turret;

/**
 * Shared turret aiming math for TeleOp and auto. Pure logic, degrees, + = left (CCW from above).
 *
 * <p>Given where the target is RELATIVE TO THE ROBOT (any angle, from the field model or from the camera), it
 * picks a reachable turret angle and, when the target is near or past the turret's soft limits, asks the
 * chassis to turn so the turret can come back toward the middle.
 *
 * <ul>
 *   <li>Reachable equivalent: the target angle plus or minus 360 that is inside the limits and closest to where the
 *       turret is now. The turret never goes through the region outside its limits (the "rear" region).</li>
 *   <li>Out of reach: the turret waits at the nearer limit and the chassis is asked to turn.</li>
 *   <li>Chassis assist: starts when the needed angle passes {@code assistEnterFraction} of the limit and stops only
 *       when it is back inside {@code assistExitFraction} (hysteresis, so it does not flick on and off). The request
 *       ramps, never jumps, and it is zero while localization is bad or the driver is turning.</li>
 * </ul>
 */
public final class TurretAimSolver {
    public static final class Config {
        public double minDeg = -60, maxDeg = 60;
        /** Assist starts past this fraction of a limit, ends inside the exit fraction. */
        public double assistEnterFraction = 0.80, assistExitFraction = 0.55;
        /** Chassis deg/s requested per degree past the exit band, and the most ever requested. */
        public double assistGain = 2.0, assistMaxDegPerSec = 90;
        /** How fast the request may grow, deg/s per second. */
        public double assistRampDegPerSec2 = 240;
    }

    public static final class Output {
        /** Turret angle to command (inside limits), NaN when there is no target. */
        public double commandDeg = Double.NaN;
        /** The target cannot be reached right now: the turret is waiting at a limit. */
        public boolean outOfReach;
        /** Chassis yaw rate wanted, deg/s, + = turn left. 0 = no request. */
        public double chassisDegPerSec;
        public boolean assisting;
    }

    private final Config c;
    private boolean assisting;
    private double request;

    public TurretAimSolver(Config c) {
        if (!(c.minDeg < 0 && c.maxDeg > 0) || c.maxDeg - c.minDeg >= 360) throw new IllegalArgumentException("limits must straddle 0 and be under 360 deg apart");
        if (!(c.assistExitFraction < c.assistEnterFraction && c.assistEnterFraction <= 1)) throw new IllegalArgumentException("assist exit must be inside enter");
        this.c = c;
    }

    /**
     * @param wantDeg        where the target is relative to the robot's front, any angle; NaN = no target
     * @param measuredDeg    turret angle now (measured), NaN if unknown
     * @param localizationOk heading/position trustworthy (assist only then)
     * @param driverTurning  the driver is turning the robot: assist backs off
     */
    public Output solve(double wantDeg, double measuredDeg, boolean localizationOk, boolean driverTurning, double dt) {
        Output o = new Output();
        double from = Double.isFinite(measuredDeg) ? measuredDeg : 0;
        double need = Double.NaN;
        if (Double.isFinite(wantDeg)) {
            // All equivalents of the target angle, nearest to the turret first.
            double base = wantDeg - 360 * Math.round((wantDeg - from) / 360);
            double best = Double.NaN;
            for (int k = -1; k <= 1; k++) {
                double a = base + 360 * k;
                if (a >= c.minDeg && a <= c.maxDeg && (Double.isNaN(best) || Math.abs(a - from) < Math.abs(best - from))) best = a;
            }
            // "Need" is the target's angle in the robot's -180..180 frame: what the chassis must fix.
            need = wantDeg - 360 * Math.round(wantDeg / 360);
            if (Double.isFinite(best)) o.commandDeg = best;
            else {
                o.outOfReach = true;
                o.commandDeg = need > 0 ? c.maxDeg : c.minDeg;
            }
        }
        // Chassis assist with hysteresis.
        double wanted = 0;
        if (Double.isFinite(need) && localizationOk && !driverTurning) {
            double limit = need >= 0 ? c.maxDeg : -c.minDeg;
            double frac = Math.abs(need) / limit;
            if (!assisting && frac > c.assistEnterFraction) assisting = true;
            if (assisting && frac < c.assistExitFraction) assisting = false;
            if (assisting) {
                double past = Math.abs(need) - c.assistExitFraction * limit;
                wanted = Math.signum(need) * Math.min(c.assistMaxDegPerSec, c.assistGain * Math.max(0, past));
            }
        } else assisting = false;
        // Ramp up gently; drop at once (stopping is always safe).
        double step = c.assistRampDegPerSec2 * Math.max(0, dt);
        if (request != 0 && Math.signum(wanted) != Math.signum(request)) request = 0;
        if (Math.abs(wanted) <= Math.abs(request)) request = wanted;
        else request += Math.signum(wanted) * Math.min(step, Math.abs(wanted) - Math.abs(request));
        o.chassisDegPerSec = request;
        o.assisting = assisting;
        return o;
    }

    /** Robot-relative bearing (deg, + = left) to a field point, from the robot pose. */
    public static double bearingDeg(double robotX, double robotY, double headingDeg, double targetX, double targetY) {
        double field = Math.toDegrees(Math.atan2(targetY - robotY, targetX - robotX));
        double rel = field - headingDeg;
        return rel - 360 * Math.round(rel / 360);
    }
}
