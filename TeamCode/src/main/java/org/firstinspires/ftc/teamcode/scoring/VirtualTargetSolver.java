package org.firstinspires.ftc.teamcode.scoring;

import java.util.Locale;

/**
 * Moving shots (M1): aim at the VIRTUAL target. Pure logic. Robot frame: X forward, Y left; + angles = left.
 *
 * <p>The ball keeps the muzzle's velocity when it leaves (robot translation, plus the robot's spin at the turret pivot,
 * plus the total spin at the muzzle arm). Over the release delay and the flight it drifts by v x t, so we aim at
 * {@code target - v * t}. The flight time depends on the distance, and the distance to the virtual target is not the
 * real one, so this repeats: t = release + flight(distance to the virtual target), until the distance stops changing.
 * The flight time comes from the MEASURED {@link FlightTimeTable}; nothing is guessed or extrapolated.
 *
 * <p>Refused (never a guess): no flight time for the distance, not converged, or a lead larger than
 * {@link Config#maxLeadDeg} (a bad speed reading must never swing the shot far off the HIVE).
 */
public final class VirtualTargetSolver {
    public interface FlightTime {
        /** Flight time for this distance (in the shot table's distance units), s; NaN if not measured. */
        double sec(double tableDistanceIn);
    }

    public static final class Config {
        /** Feeder start to ball leaving the wheel, s. */
        public double releaseDelaySec = 0;
        /** Muzzle position in front of the turret pivot, inches. */
        public double muzzleForwardIn = 0;
        /** 0 = no compensation, 1 = full (the "lead" pit adjustment). */
        public double scale = 1;
        public int maxIterations = 6;
        public double convergeIn = 0.25;
        /** Largest lead ever allowed, deg either way. */
        public double maxLeadDeg = 15;
    }

    public static final class Result {
        public boolean ok;
        public String why = "";
        /** Aim this far LEFT of the real target bearing, deg. */
        public double aimLeftDeg;
        /** Pivot distance to the virtual target, inches (kinematic units). */
        public double effectiveIn = Double.NaN;
        public double flightSec = Double.NaN, totalSec = Double.NaN;
        /** Where the ball would land relative to the real target if fired with NO lead, inches (diagnostic). */
        public double driftIn = Double.NaN;
        public int iterations;

        public String describe() {
            return ok ? String.format(Locale.US, "lead %+.1f deg, eff %.0f in, flight %.2f s (%d it)", aimLeftDeg, effectiveIn, flightSec, iterations) : why;
        }
    }

    private VirtualTargetSolver() { }

    /**
     * @param targetBearingDeg turret angle (deg, + left) that points at the real aim point; turretDeg the measured
     *                         turret angle (for the muzzle position)
     * @param distanceIn       horizontal pivot-to-aim-point distance, inches
     * @param tableScale       shot-table distance = kinematic distance x this (the Match TeleOp passes tagRange/pivot)
     * @param vForward         robot speed along its front, in/s; vLeft to its left; yawDegPerSec + left;
     *                         turretVelDegPerSec turret rate relative to the robot
     */
    public static Result solve(Config c, FlightTime flight, double targetBearingDeg, double turretDeg, double distanceIn, double tableScale,
                               double vForward, double vLeft, double yawDegPerSec, double turretVelDegPerSec,
                               double pivotForwardIn, double pivotLeftIn) {
        Result r = new Result();
        double b = Double.isFinite(targetBearingDeg) ? targetBearingDeg : turretDeg;
        double a = Double.isFinite(turretDeg) ? turretDeg : b;
        if (!Double.isFinite(b) || !Double.isFinite(distanceIn) || distanceIn <= 1) { r.why = "no target distance/bearing for a moving shot"; return r; }
        if (!Double.isFinite(vForward) || !Double.isFinite(vLeft) || !Double.isFinite(yawDegPerSec)) { r.why = "no motion data"; return r; }
        double scale = Double.isFinite(tableScale) && tableScale > 0 ? tableScale : 1;
        double ar = Math.toRadians(a), w = Math.toRadians(yawDegPerSec), wt = Math.toRadians(yawDegPerSec + (Double.isFinite(turretVelDegPerSec) ? turretVelDegPerSec : 0));
        double mx = c.muzzleForwardIn * Math.cos(ar), my = c.muzzleForwardIn * Math.sin(ar);
        double vx = vForward - w * pivotLeftIn - wt * my, vy = vLeft + w * pivotForwardIn + wt * mx;
        double br = Math.toRadians(b), tx = distanceIn * Math.cos(br), ty = distanceIn * Math.sin(br);
        double eff = distanceIn;
        boolean converged = false;
        double vxs = c.scale * vx, vys = c.scale * vy;
        for (int i = 0; i < c.maxIterations; i++) {
            r.iterations = i + 1;
            double f = flight.sec(eff * scale);
            if (!Double.isFinite(f) || f <= 0) {
                r.why = String.format(Locale.US, "no measured flight time at %.0f in (Setup 9)", eff * scale);
                return r;
            }
            double t = c.releaseDelaySec + f;
            double nx = tx - vxs * t, ny = ty - vys * t, next = Math.hypot(nx, ny);
            r.flightSec = f; r.totalSec = t;
            r.aimLeftDeg = Math.toDegrees(Math.atan2(ny, nx)) - b;
            r.aimLeftDeg -= 360 * Math.round(r.aimLeftDeg / 360);
            r.driftIn = Math.hypot(vx, vy) * t;
            boolean done = Math.abs(next - eff) < c.convergeIn;
            eff = next;
            if (done) { converged = true; break; }
        }
        r.effectiveIn = eff;
        if (!converged) { r.why = "moving-shot aim did not settle: slow down"; return r; }
        if (Math.abs(r.aimLeftDeg) > c.maxLeadDeg) {
            r.why = String.format(Locale.US, "lead %.0f deg is more than the %.0f deg limit: slow down", r.aimLeftDeg, c.maxLeadDeg);
            return r;
        }
        r.ok = true;
        return r;
    }
}
