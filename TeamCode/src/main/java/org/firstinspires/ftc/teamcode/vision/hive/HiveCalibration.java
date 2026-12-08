package org.firstinspires.ftc.teamcode.vision.hive;

import java.io.IOException;
import java.io.StringReader;
import java.util.ArrayList;
import java.util.List;
import java.util.Properties;

/**
 * Everything Setup 6 (Vision) measures, saved with a revision. Pure logic. Nothing is assumed: an untaught value is
 * NaN, and the targeting code reports what is missing instead of guessing.
 *
 * <ul>
 *   <li>{@link CameraGeometry}: upside-down flag, pitch, yaw, lens and pivot positions.</li>
 *   <li>Tag-plane tilt of each CELL's cluster when that CELL is UP and when it is DOWN (taught with the real HIVE in
 *       both states). This is how the HIVE orientation is read from a single cluster, without needing both CELLs in
 *       view. A CELL with nothing taught borrows the same CELL position of the other alliance (mirror image).</li>
 *   <li>Aim offset: from the centre of the cluster the camera sees to the middle of the scoring opening, for each
 *       observed cluster and HIVE state, as a sideways (along the cluster) and a depth (toward the camera) distance.
 *       Taught by aiming at the opening by hand and recording.</li>
 * </ul>
 */
public final class HiveCalibration {
    public static final int REVISION = 1;
    public static final String FILE = "biobuzz_hive_calibration.txt";

    public int revision = REVISION;
    public final CameraGeometry camera = new CameraGeometry();
    /** Tilt of the cluster normal above horizontal (deg) with that CELL UP / DOWN. Index = Cell ordinal. */
    public final double[] tiltUpDeg = nan(4), tiltDownDeg = nan(4);
    public double tiltToleranceDeg = 10;
    /** [observed cell][0 = FAR_UP, 1 = AUDIENCE_UP]: offsets to the opening, inches. */
    public final double[][] lateralIn = {nan(2), nan(2), nan(2), nan(2)}, depthIn = {nan(2), nan(2), nan(2), nan(2)};
    /** Competition safety switches (Setup 6 can turn them off only after testing). */
    public boolean requireKnownOrientation = true, requireAimPoint = true;
    /**
     * R06/R11: mirrored values (a CELL borrowing the other alliance's teaching) are only used once Setup 6 has checked
     * the mirror against a real view of that side. Until then a CELL without its own teaching is "not taught".
     */
    public boolean mirrorValidated;
    /**
     * R06: single-tag orientation from the Limelight's per-tag 3D pose. Which tag axis is the face normal in camera
     * space (one of +X,-X,+Y,-Y,+Z,-Z) and whether Setup 6 VALIDATED it against multi-tag plane fits. Off until then.
     */
    public String tagNormalAxis = "";
    public boolean singleTagNormalValidated;
    /** Latency (Setup 6 synchronized-motion check), seconds added to the Limelight's own staleness; NaN = not measured. */
    public double extraLatencySec = Double.NaN;

    private static double[] nan(int n) { double[] a = new double[n]; java.util.Arrays.fill(a, Double.NaN); return a; }

    public static HiveTagMap.Cell mirror(HiveTagMap.Cell c) {
        switch (c) {
            case RED_FAR: return HiveTagMap.Cell.BLUE_FAR;
            case BLUE_FAR: return HiveTagMap.Cell.RED_FAR;
            case RED_AUDIENCE: return HiveTagMap.Cell.BLUE_AUDIENCE;
            default: return HiveTagMap.Cell.RED_AUDIENCE;
        }
    }

    public double tiltUp(HiveTagMap.Cell c) { return pick(tiltUpDeg, c); }

    public double tiltDown(HiveTagMap.Cell c) { return pick(tiltDownDeg, c); }

    private double pick(double[] a, HiveTagMap.Cell c) {
        double v = a[c.ordinal()];
        return Double.isFinite(v) ? v : mirrorValidated ? a[mirror(c).ordinal()] : Double.NaN;
    }

    public boolean tiltTaught(HiveTagMap.Cell c) { return Double.isFinite(tiltUp(c)) && Double.isFinite(tiltDown(c)) && Math.abs(tiltUp(c) - tiltDown(c)) > 2 * tiltToleranceDeg; }

    public double[] aimOffset(HiveTagMap.Cell observed, HiveState s) {
        if (!s.known()) return null;
        int k = s == HiveState.FAR_UP ? 0 : 1;
        double lat = lateralIn[observed.ordinal()][k], dep = depthIn[observed.ordinal()][k];
        if ((!Double.isFinite(lat) || !Double.isFinite(dep)) && mirrorValidated) { lat = lateralIn[mirror(observed).ordinal()][k]; dep = depthIn[mirror(observed).ordinal()][k]; lat = -lat; }
        return Double.isFinite(lat) && Double.isFinite(dep) ? new double[]{lat, dep} : null;
    }

    public List<String> problems() {
        List<String> p = new ArrayList<String>();
        if (revision != REVISION) p.add("vision calibration revision " + revision + " is not " + REVISION);
        if (!camera.orientationVerified) p.add("camera orientation not verified (Setup 6)");
        if (!Double.isFinite(camera.pitchDeg)) p.add("camera pitch not measured");
        if (!Double.isFinite(camera.camUpIn)) p.add("camera height above the turret pivot not measured");
        boolean anyTilt = false, anyAim = false;
        for (HiveTagMap.Cell c : HiveTagMap.Cell.values()) { anyTilt |= tiltTaught(c); anyAim |= aimOffset(c, HiveState.FAR_UP) != null || aimOffset(c, HiveState.AUDIENCE_UP) != null; }
        if (!anyTilt) p.add("HIVE orientation not taught (both states)");
        if (!anyAim) p.add("aim point (tag -> opening) not taught");
        return p;
    }

    public String toText() {
        StringBuilder b = new StringBuilder("# HIVE vision calibration (Setup 6)\nrevision=" + revision + "\n");
        CameraGeometry g = camera;
        b.append("upsideDown=").append(g.upsideDown).append("\npitchDeg=").append(g.pitchDeg).append("\nyawDeg=").append(g.yawDeg)
                .append("\ncamForwardIn=").append(g.camForwardIn).append("\ncamLeftIn=").append(g.camLeftIn).append("\ncamUpIn=").append(g.camUpIn)
                .append("\npivotForwardIn=").append(g.pivotForwardIn).append("\npivotLeftIn=").append(g.pivotLeftIn)
                .append("\norientationVerified=").append(g.orientationVerified).append("\ntiltToleranceDeg=").append(tiltToleranceDeg)
                .append("\nrequireKnownOrientation=").append(requireKnownOrientation).append("\nrequireAimPoint=").append(requireAimPoint)
                .append("\nmirrorValidated=").append(mirrorValidated).append("\ntagNormalAxis=").append(tagNormalAxis)
                .append("\nsingleTagNormalValidated=").append(singleTagNormalValidated).append("\nextraLatencySec=").append(extraLatencySec).append('\n');
        for (HiveTagMap.Cell c : HiveTagMap.Cell.values()) {
            int i = c.ordinal();
            b.append("tiltUp.").append(c).append('=').append(tiltUpDeg[i]).append('\n').append("tiltDown.").append(c).append('=').append(tiltDownDeg[i]).append('\n');
            for (int k = 0; k < 2; k++) b.append("lateral.").append(c).append('.').append(k).append('=').append(lateralIn[i][k]).append('\n')
                    .append("depth.").append(c).append('.').append(k).append('=').append(depthIn[i][k]).append('\n');
        }
        return b.toString();
    }

    public static HiveCalibration fromText(String text) {
        HiveCalibration h = new HiveCalibration();
        if (text == null) return h;
        Properties p = new Properties();
        try { p.load(new StringReader(text)); } catch (IOException | IllegalArgumentException e) { h.revision = 0; return h; }
        h.revision = (int) num(p, "revision", 0);
        CameraGeometry g = h.camera;
        g.upsideDown = Boolean.parseBoolean(p.getProperty("upsideDown", "true").trim());
        g.pitchDeg = num(p, "pitchDeg", Double.NaN); g.yawDeg = num(p, "yawDeg", 0);
        g.camForwardIn = num(p, "camForwardIn", 0); g.camLeftIn = num(p, "camLeftIn", 0); g.camUpIn = num(p, "camUpIn", Double.NaN);
        g.pivotForwardIn = num(p, "pivotForwardIn", 0); g.pivotLeftIn = num(p, "pivotLeftIn", 0);
        g.orientationVerified = Boolean.parseBoolean(p.getProperty("orientationVerified", "false").trim());
        h.tiltToleranceDeg = num(p, "tiltToleranceDeg", 10);
        h.requireKnownOrientation = !"false".equalsIgnoreCase(p.getProperty("requireKnownOrientation", "true").trim());
        h.requireAimPoint = !"false".equalsIgnoreCase(p.getProperty("requireAimPoint", "true").trim());
        h.mirrorValidated = Boolean.parseBoolean(p.getProperty("mirrorValidated", "false").trim());
        h.tagNormalAxis = p.getProperty("tagNormalAxis", "").trim();
        h.singleTagNormalValidated = Boolean.parseBoolean(p.getProperty("singleTagNormalValidated", "false").trim());
        h.extraLatencySec = num(p, "extraLatencySec", Double.NaN);
        for (HiveTagMap.Cell c : HiveTagMap.Cell.values()) {
            int i = c.ordinal();
            h.tiltUpDeg[i] = num(p, "tiltUp." + c, Double.NaN);
            h.tiltDownDeg[i] = num(p, "tiltDown." + c, Double.NaN);
            for (int k = 0; k < 2; k++) { h.lateralIn[i][k] = num(p, "lateral." + c + "." + k, Double.NaN); h.depthIn[i][k] = num(p, "depth." + c + "." + k, Double.NaN); }
        }
        return h;
    }

    private static double num(Properties p, String key, double fallback) {
        try { double v = Double.parseDouble(p.getProperty(key, "").trim()); return Double.isNaN(v) ? fallback : v; }
        catch (NumberFormatException e) { return fallback; }
    }
}
