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

    public TagObservation(int id, double txDeg, double tyDeg, double xIn, double yIn, double zIn, double timeSec) {
        this.id = id;
        this.txDeg = txDeg;
        this.tyDeg = tyDeg;
        this.xIn = xIn;
        this.yIn = yIn;
        this.zIn = zIn;
        this.timeSec = timeSec;
    }

    public boolean has3d() { return Double.isFinite(xIn) && Double.isFinite(yIn) && Double.isFinite(zIn) && zIn > 1; }

    public double rangeIn() { return has3d() ? Math.sqrt(xIn * xIn + yIn * yIn + zIn * zIn) : Double.NaN; }

    /** Height above the camera, inches, for a camera pitched UP by pitchDeg. */
    public double heightIn(double pitchDeg) {
        double p = Math.toRadians(pitchDeg);
        return -yIn * Math.cos(p) + zIn * Math.sin(p);
    }
}
