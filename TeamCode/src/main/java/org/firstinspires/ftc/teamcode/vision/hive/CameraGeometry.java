package org.firstinspires.ftc.teamcode.vision.hive;

/**
 * The full 3D transform from Limelight camera space to the turret, the robot and the field. Pure logic. Inches,
 * degrees; turret/robot frames are X forward, Y LEFT, Z UP; angles + = left (CCW from above).
 *
 * <p>Limelight camera space: x right, y DOWN, z out of the lens (as the camera sees its own image). Mounted UPSIDE
 * DOWN, the camera's own "right" and "down" point to the robot's left and up: that is a 180 deg roll about the
 * lens axis, so BOTH x and y flip, not just tx. Then the camera's pitch (lens tipped up) and yaw (lens turned left
 * of the turret axis), then its position on the turret, then the turret's angle and its pivot's position on the
 * robot. Every value is measured in Setup 6 (Vision); nothing is assumed except the upside-down flag's default,
 * which Setup 6 must confirm.
 */
public final class CameraGeometry {
    public boolean upsideDown = true;
    /** Lens tipped UP by this much, deg. NaN = not measured. */
    public double pitchDeg = Double.NaN;
    /** Lens points this far LEFT of the turret's forward axis, deg. */
    public double yawDeg = 0;
    /** Lens position relative to the turret pivot, turret frame at turret angle 0, inches. */
    public double camForwardIn = 0, camLeftIn = 0, camUpIn = Double.NaN;
    /** Turret pivot relative to the robot centre (Pinpoint's reference point), inches. */
    public double pivotForwardIn = 0, pivotLeftIn = 0;
    /** Setup 6 checked: camera orientation (upside down or not) and the left/right sign. */
    public boolean orientationVerified;

    public boolean has3d() { return Double.isFinite(pitchDeg) && Double.isFinite(camUpIn); }

    /** Camera-space point (Limelight x right, y down, z forward) to the turret frame. Returns {X, Y, Z}. */
    public double[] cameraToTurret(double x, double y, double z) {
        if (upsideDown) { x = -x; y = -y; }
        double f = z, l = -x, u = -y;
        double p = Math.toRadians(Double.isFinite(pitchDeg) ? pitchDeg : 0), w = Math.toRadians(yawDeg);
        double f1 = f * Math.cos(p) - u * Math.sin(p), u1 = f * Math.sin(p) + u * Math.cos(p);
        double f2 = f1 * Math.cos(w) - l * Math.sin(w), l2 = f1 * Math.sin(w) + l * Math.cos(w);
        return new double[]{f2 + camForwardIn, l2 + camLeftIn, u1 + (Double.isFinite(camUpIn) ? camUpIn : 0)};
    }

    /** A camera-space direction (no translation) to the turret frame. */
    public double[] cameraDirToTurret(double x, double y, double z) {
        double[] a = cameraToTurret(x, y, z), o = cameraToTurret(0, 0, 0);
        return new double[]{a[0] - o[0], a[1] - o[1], a[2] - o[2]};
    }

    /** Turret-frame point to the robot frame for this turret angle. */
    public double[] turretToRobot(double[] t, double turretDeg) {
        double a = Math.toRadians(turretDeg), c = Math.cos(a), s = Math.sin(a);
        return new double[]{pivotForwardIn + t[0] * c - t[1] * s, pivotLeftIn + t[0] * s + t[1] * c, t[2]};
    }

    /** Robot-frame point to the field (odometry) frame. */
    public static double[] robotToField(double[] r, double robotX, double robotY, double headingDeg) {
        double a = Math.toRadians(headingDeg), c = Math.cos(a), s = Math.sin(a);
        return new double[]{robotX + r[0] * c - r[1] * s, robotY + r[0] * s + r[1] * c, r[2]};
    }

    /** Field point to the robot frame. */
    public static double[] fieldToRobot(double[] f, double robotX, double robotY, double headingDeg) {
        double a = Math.toRadians(headingDeg), c = Math.cos(a), s = Math.sin(a), dx = f[0] - robotX, dy = f[1] - robotY;
        return new double[]{dx * c + dy * s, -dx * s + dy * c, f[2]};
    }

    /** Horizontal angle (deg, + left) from the turret's forward axis to the target from tx alone (no 3D). */
    public double txToLeftDeg(double txDeg) { return (upsideDown ? txDeg : -txDeg) + yawDeg; }

    /** Turret angle that points the turret's axis (the shooter) at a robot-frame point. */
    public double turretAngleTo(double[] robotPoint) {
        return Math.toDegrees(Math.atan2(robotPoint[1] - pivotLeftIn, robotPoint[0] - pivotForwardIn));
    }
}
