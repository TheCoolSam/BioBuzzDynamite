package org.firstinspires.ftc.teamcode.vision.hive;

/**
 * One AprilTag in one Limelight frame. Camera space as Limelight reports it: x right, y DOWN, z forward,
 * inches (NaN if no 3D pose). txDeg is the horizontal angle, + = tag RIGHT of the image centre (Limelight's sign).
 */
public final class TagObservation {
    public final int id;
    public final double txDeg, tyDeg, xIn, yIn, zIn;
    /** When the frame was captured, seconds on the same clock as the caller's "now". */
    public final double timeSec;
    /**
     * Optional: the tag's face normal in camera space (Limelight x right, y down, z forward), unit vector, from its
     * per-tag 3D orientation; null if not available. Only USED when Setup 6 validated it (HiveCalibration).
     */
    public double[] normalCam;

    public TagObservation(int id, double txDeg, double tyDeg, double xIn, double yIn, double zIn, double timeSec) {
        this.id = id;
        this.txDeg = txDeg;
        this.tyDeg = tyDeg;
        this.xIn = xIn;
        this.yIn = yIn;
        this.zIn = zIn;
        this.timeSec = timeSec;
    }

    public TagObservation withNormal(double[] n) { this.normalCam = n; return this; }

    /**
     * Face normal in camera space from a tag orientation given as yaw/pitch/roll (deg, rotation order Z-Y-X) and the
     * tag axis that is its face normal ("+X","-X","+Y","-Y","+Z","-Z"). Which axis is right is NOT assumed: Setup 6
     * picks it by comparing with multi-tag plane fits and only then enables it.
     */
    public static double[] normalFromYpr(double yawDeg, double pitchDeg, double rollDeg, String axis) {
        if (axis == null || axis.length() != 2 || !(Double.isFinite(yawDeg) && Double.isFinite(pitchDeg) && Double.isFinite(rollDeg))) return null;
        double sgn = axis.charAt(0) == '-' ? -1 : 1;
        double[] a = axis.charAt(1) == 'X' ? new double[]{sgn, 0, 0} : axis.charAt(1) == 'Y' ? new double[]{0, sgn, 0} : new double[]{0, 0, sgn};
        double y = Math.toRadians(yawDeg), p = Math.toRadians(pitchDeg), r = Math.toRadians(rollDeg);
        // R = Rz(y) Ry(p) Rx(r)
        double[] v = {a[0], a[1] * Math.cos(r) - a[2] * Math.sin(r), a[1] * Math.sin(r) + a[2] * Math.cos(r)};
        v = new double[]{v[0] * Math.cos(p) + v[2] * Math.sin(p), v[1], -v[0] * Math.sin(p) + v[2] * Math.cos(p)};
        v = new double[]{v[0] * Math.cos(y) - v[1] * Math.sin(y), v[0] * Math.sin(y) + v[1] * Math.cos(y), v[2]};
        return v;
    }

    public boolean has3d() { return Double.isFinite(xIn) && Double.isFinite(yIn) && Double.isFinite(zIn) && zIn > 1; }

    public double rangeIn() { return has3d() ? Math.sqrt(xIn * xIn + yIn * yIn + zIn * zIn) : Double.NaN; }

    /** Height above the camera, inches, for a camera pitched UP by pitchDeg. */
    public double heightIn(double pitchDeg) {
        double p = Math.toRadians(pitchDeg);
        return -yIn * Math.cos(p) + zIn * Math.sin(p);
    }
}
