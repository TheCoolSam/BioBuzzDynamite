package org.firstinspires.ftc.teamcode.vision.hive;

import java.util.Locale;

/**
 * Persistent HIVE world model (R05). Pure logic, inches/degrees, odometry (field) frame, + = left (CCW).
 *
 * <p>Three different things, kept apart on purpose:
 * <ol>
 *   <li><b>Where the HIVE structure is</b> (fixed all match): a field-frame position with a covariance, fused from
 *       every compensated sighting with a Kalman update and a Mahalanobis outlier gate. It never moves on its own,
 *       so it is remembered for the whole match (until localization is reset, when it is TRANSFORMED with the reset,
 *       or forgotten if the reset is unknown).</li>
 *   <li><b>Which CELL is up</b> (can go stale): owned by {@link HiveTargeting} with its own freshness.</li>
 *   <li><b>The exact opening</b> (changes when it tips): the aim point in {@link HiveTargeting}, cleared on a tip.</li>
 * </ol>
 * Remembering the structure is NEVER permission to fire: it only drives the predicted bearing (turret pre-aim,
 * reacquisition, unwind planning). Shots still need a fresh, compensated opening.
 *
 * <p>Without a sighting, the bearing is propagated from the Pinpoint pose; its uncertainty grows with the time since
 * the last sighting (odometry drift) on top of the position covariance.
 */
public final class HiveWorldModel {
    public static final class Config {
        /** Sighting noise: base + this fraction of the range (1 sigma, inches). */
        public double baseSigmaIn = 2.0, rangeSigmaFraction = 0.04;
        /** Reject sightings further than this many sigmas from the estimate (after it has converged). */
        public double gateSigmas = 3.5;
        /** After this many rejected sightings IN A ROW the estimate is re-started from the new data (it was wrong). */
        public int maxConsecutiveRejects = 8;
        /** Odometry drift, inches per second since the last sighting (1 sigma). */
        public double driftInPerSec = 0.5;
        /** Sightings needed before the estimate counts as known. */
        public int minSightings = 3;
        /** Official field prior: only used with a VALIDATED initial pose (auto start on the wall). */
        public double priorSigmaIn = 12;
    }

    private final Config c;
    private double x = Double.NaN, y = Double.NaN, z = Double.NaN, varX, varY, cov;
    private int sightings, rejectsInRow, rejectedTotal;
    private double lastSightingSec = Double.NEGATIVE_INFINITY;
    private boolean fromPrior;

    public HiveWorldModel(Config c) { this.c = c; }

    public boolean known() { return Double.isFinite(x) && (sightings >= c.minSightings || fromPrior); }

    public int sightings() { return sightings; }

    public int rejected() { return rejectedTotal; }

    public double[] position() { return known() ? new double[]{x, y, z} : null; }

    /**
     * Start from the official field position. Only call when the initial robot pose is VALIDATED (auto started square
     * on its tape mark with the field-frame pose set); never from a guess.
     */
    public void prior(double fx, double fy, double fz) {
        x = fx; y = fy; z = fz;
        varX = varY = c.priorSigmaIn * c.priorSigmaIn; cov = 0;
        fromPrior = true;
    }

    /**
     * One compensated sighting of the HIVE (a cluster centre) in the field frame.
     *
     * @param rangeIn camera-to-target range (sets the measurement noise)
     * @return true if fused, false if rejected as an outlier
     */
    public boolean observe(double fx, double fy, double fz, double rangeIn, double nowSec) {
        if (!(Double.isFinite(fx) && Double.isFinite(fy) && Double.isFinite(fz))) return false;
        double s = c.baseSigmaIn + c.rangeSigmaFraction * (Double.isFinite(rangeIn) ? rangeIn : 60);
        double r = s * s;
        if (Double.isNaN(x)) { x = fx; y = fy; z = fz; varX = varY = r; cov = 0; sightings = 1; lastSightingSec = nowSec; return true; }
        // Innovation and its covariance S = P + R (2D horizontal).
        double dx = fx - x, dy = fy - y;
        double sxx = varX + r, syy = varY + r, sxy = cov;
        double det = sxx * syy - sxy * sxy;
        double m2 = det > 1e-9 ? (dx * dx * syy - 2 * dx * dy * sxy + dy * dy * sxx) / det : 0;
        if (sightings >= c.minSightings && m2 > c.gateSigmas * c.gateSigmas) {
            rejectedTotal++;
            if (++rejectsInRow >= c.maxConsecutiveRejects) {   // consistently elsewhere: our estimate was wrong
                x = fx; y = fy; z = fz; varX = varY = r; cov = 0; sightings = 1; rejectsInRow = 0; fromPrior = false; lastSightingSec = nowSec;
                return true;
            }
            return false;
        }
        rejectsInRow = 0;
        // Kalman gain K = P S^-1 (2x2).
        double ixx = syy / det, iyy = sxx / det, ixy = -sxy / det;
        double kxx = varX * ixx + cov * ixy, kxy = varX * ixy + cov * iyy, kyx = cov * ixx + varY * ixy, kyy = cov * ixy + varY * iyy;
        x += kxx * dx + kxy * dy;
        y += kyx * dx + kyy * dy;
        double nvx = (1 - kxx) * varX - kxy * cov, nvy = (1 - kyy) * varY - kyx * cov, ncov = (1 - kxx) * cov - kxy * varY;
        varX = Math.max(1e-4, nvx); varY = Math.max(1e-4, nvy); cov = ncov;
        z += (fz - z) / Math.min(20, sightings + 1);
        sightings++;
        lastSightingSec = nowSec;
        return true;
    }

    /** Horizontal 1-sigma position uncertainty now, inches (covariance + drift since the last sighting). */
    public double sigmaIn(double nowSec) {
        if (Double.isNaN(x)) return Double.POSITIVE_INFINITY;
        double drift = Double.isFinite(lastSightingSec) ? c.driftInPerSec * Math.max(0, nowSec - lastSightingSec) : 0;
        return Math.sqrt(Math.max(varX, varY)) + drift;
    }

    /**
     * Robot-frame bearing from the TURRET PIVOT to the HIVE (deg, + left): atan2(target - pivot) minus the chassis
     * heading, with the pivot offset rotated into the field frame. NaN if unknown.
     */
    public double bearingDeg(double robotX, double robotY, double headingDeg, double pivotForwardIn, double pivotLeftIn) {
        if (!known() || !(Double.isFinite(robotX) && Double.isFinite(robotY) && Double.isFinite(headingDeg))) return Double.NaN;
        double h = Math.toRadians(headingDeg);
        double px = robotX + pivotForwardIn * Math.cos(h) - pivotLeftIn * Math.sin(h);
        double py = robotY + pivotForwardIn * Math.sin(h) + pivotLeftIn * Math.cos(h);
        double rel = Math.toDegrees(Math.atan2(y - py, x - px)) - headingDeg;
        return rel - 360 * Math.round(rel / 360);
    }

    /** Horizontal distance from the pivot, inches; NaN if unknown. */
    public double rangeIn(double robotX, double robotY, double headingDeg, double pivotForwardIn, double pivotLeftIn) {
        if (!known() || !(Double.isFinite(robotX) && Double.isFinite(robotY) && Double.isFinite(headingDeg))) return Double.NaN;
        double h = Math.toRadians(headingDeg);
        double px = robotX + pivotForwardIn * Math.cos(h) - pivotLeftIn * Math.sin(h);
        double py = robotY + pivotForwardIn * Math.sin(h) + pivotLeftIn * Math.cos(h);
        return Math.hypot(x - px, y - py);
    }

    /** Bearing 1-sigma, deg, at this range. */
    public double bearingSigmaDeg(double rangeIn, double nowSec) {
        if (!(rangeIn > 1)) return 180;
        return Math.toDegrees(Math.atan2(sigmaIn(nowSec), rangeIn));
    }

    /**
     * Localization was reset (e.g. Pinpoint re-zeroed): the robot did not move, so re-express the HIVE through the
     * robot frame from the old pose to the new one. Unknown old/new pose = forget (never keep a wrong frame).
     */
    public void localizationReset(double[] oldPose, double[] newPose) {
        if (Double.isNaN(x)) return;
        if (oldPose == null || newPose == null || !finite(oldPose) || !finite(newPose)) { forget(); return; }
        double[] r = CameraGeometry.fieldToRobot(new double[]{x, y, z}, oldPose[0], oldPose[1], oldPose[2]);
        double[] f = CameraGeometry.robotToField(r, newPose[0], newPose[1], newPose[2]);
        double a = Math.toRadians(newPose[2] - oldPose[2]), ca = Math.cos(a), sa = Math.sin(a);
        double nvx = ca * ca * varX - 2 * ca * sa * cov + sa * sa * varY, nvy = sa * sa * varX + 2 * ca * sa * cov + ca * ca * varY;
        double ncov = ca * sa * (varX - varY) + (ca * ca - sa * sa) * cov;
        x = f[0]; y = f[1]; varX = nvx; varY = nvy; cov = ncov;
    }

    public void forget() { x = y = z = Double.NaN; sightings = 0; rejectsInRow = 0; fromPrior = false; lastSightingSec = Double.NEGATIVE_INFINITY; }

    public String describe(double nowSec) {
        if (Double.isNaN(x)) return "HIVE position unknown";
        return String.format(Locale.US, "HIVE at (%.0f, %.0f) +-%.1f in, %d sightings%s, %d rejected", x, y, sigmaIn(nowSec), sightings, fromPrior ? " (+ field prior)" : "", rejectedTotal);
    }

    private static boolean finite(double[] v) { for (double d : v) if (!Double.isFinite(d)) return false; return v.length >= 3; }
}
