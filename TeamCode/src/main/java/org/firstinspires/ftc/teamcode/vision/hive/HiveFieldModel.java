package org.firstinspires.ftc.teamcode.vision.hive;

import java.util.Locale;

/**
 * Where each CELL is in the robot's odometry frame, LEARNED from the camera instead of typed in (the manual gives no
 * coordinates). Each locked, ranged sighting is turned into a field point with the robot pose and the measured turret
 * angle, and averaged. Then, with the tag out of view, the turret can still be pointed at the CELL from the robot's
 * position and heading. Pure logic, inches and degrees, + = left (CCW).
 *
 * <p>Needs: odometry position and heading, a MEASURED turret angle, and the measured camera pitch (to take the
 * height out of the range). Without them it learns nothing and {@link #bearingDeg} returns NaN.
 */
public final class HiveFieldModel {
    public static final int MIN_SIGHTINGS = 5;
    public static final double SMOOTHING = 0.2, MAX_DISAGREE_IN = 18;

    /** Camera lens distance in front of the turret's rotation axis, inches (measured; 0 if not measured). */
    public double cameraForwardIn = 0;

    private final double[] x = new double[4], y = new double[4];
    private final int[] count = new int[4];

    /**
     * One sighting. Ignored unless everything needed is finite.
     *
     * @param errorLeftDeg angle from the turret axis to the target (+ left), from {@link HiveTargetSelector}
     * @param horizontalIn horizontal distance camera to target, inches
     */
    public void observe(HiveTagMap.Cell cell, double robotX, double robotY, double headingDeg, double turretDeg,
                        double errorLeftDeg, double horizontalIn) {
        if (cell == null || !finite(robotX, robotY, headingDeg, turretDeg, errorLeftDeg, horizontalIn) || horizontalIn < 6) return;
        double axis = Math.toRadians(headingDeg + turretDeg);
        double camX = robotX + cameraForwardIn * Math.cos(axis), camY = robotY + cameraForwardIn * Math.sin(axis);
        double b = axis + Math.toRadians(errorLeftDeg);
        double tx = camX + horizontalIn * Math.cos(b), ty = camY + horizontalIn * Math.sin(b);
        int i = cell.ordinal();
        if (count[i] >= MIN_SIGHTINGS && Math.hypot(tx - x[i], ty - y[i]) > MAX_DISAGREE_IN) return;   // outlier
        if (count[i] == 0) { x[i] = tx; y[i] = ty; }
        else { double a = count[i] < MIN_SIGHTINGS ? 1.0 / (count[i] + 1) : SMOOTHING; x[i] += a * (tx - x[i]); y[i] += a * (ty - y[i]); }
        count[i]++;
    }

    public boolean known(HiveTagMap.Cell cell) { return cell != null && count[cell.ordinal()] >= MIN_SIGHTINGS; }

    /** Robot-relative bearing to the CELL (deg, + = left), NaN if not learned. */
    public double bearingDeg(HiveTagMap.Cell cell, double robotX, double robotY, double headingDeg) {
        if (!known(cell) || !finite(robotX, robotY, headingDeg, 0, 0, 0)) return Double.NaN;
        int i = cell.ordinal();
        double rel = Math.toDegrees(Math.atan2(y[i] - robotY, x[i] - robotX)) - headingDeg;
        return rel - 360 * Math.round(rel / 360);
    }

    public double distanceIn(HiveTagMap.Cell cell, double robotX, double robotY) {
        if (!known(cell)) return Double.NaN;
        return Math.hypot(x[cell.ordinal()] - robotX, y[cell.ordinal()] - robotY);
    }

    public void forget() { for (int i = 0; i < 4; i++) count[i] = 0; }

    public String describe(HiveTagMap.Cell cell) {
        if (cell == null) return "-";
        int i = cell.ordinal();
        return count[i] == 0 ? cell + " not seen" : String.format(Locale.US, "%s at (%.0f, %.0f) in, %d sightings%s", cell, x[i], y[i], count[i], known(cell) ? "" : " (learning)");
    }

    private static boolean finite(double... v) { for (double d : v) if (!Double.isFinite(d)) return false; return true; }
}
