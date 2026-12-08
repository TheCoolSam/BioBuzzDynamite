package org.firstinspires.ftc.teamcode.vision.hive;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Phase 3 R11: the measurements Setup 6 needs before the match code may use the R06 extras. Pure logic.
 * <ul>
 *   <li><b>Mirror</b>: BLUE observed tilts (both HIVE states) must match the mirrored RED teaching within tolerance.</li>
 *   <li><b>Single-tag normal</b>: which axis of the Limelight per-tag orientation is the face normal, chosen by
 *       agreement with multi-tag plane fits on full clusters; accepted only below an angle error bound.</li>
 *   <li><b>Latency</b>: with the turret sweeping in front of a still tag, the extra latency that makes the
 *       compensated (field-fixed) bearing steadiest.</li>
 * </ul>
 */
public final class VisionValidation {
    public static final String[] AXES = {"+X", "-X", "+Y", "-Y", "+Z", "-Z"};

    // ------------------------------------------------------------------ mirror
    /** @return "" if the BLUE tilts match the mirrored RED teaching for this cell, else why not */
    public static String mirrorCheck(HiveCalibration cal, HiveTagMap.Cell blueCell, double observedUpDeg, double observedDownDeg) {
        HiveTagMap.Cell red = HiveCalibration.mirror(blueCell);
        double up = cal.tiltUpDeg[red.ordinal()], down = cal.tiltDownDeg[red.ordinal()];
        if (!Double.isFinite(up) || !Double.isFinite(down)) return "teach " + red + " first (page 3)";
        if (!Double.isFinite(observedUpDeg) || !Double.isFinite(observedDownDeg)) return "measure " + blueCell + " UP and DOWN";
        double tol = cal.tiltToleranceDeg * 0.5;
        if (Math.abs(observedUpDeg - up) > tol) return String.format(Locale.US, "%s UP %.1f vs mirrored %.1f: teach BLUE separately", blueCell, observedUpDeg, up);
        if (Math.abs(observedDownDeg - down) > tol) return String.format(Locale.US, "%s DOWN %.1f vs mirrored %.1f: teach BLUE separately", blueCell, observedDownDeg, down);
        return "";
    }

    // ------------------------------------------------------------------ single-tag normal
    /** Accumulates, over full-cluster frames, the angle between each axis's per-tag normal and the plane fit. */
    public static final class NormalAxisFinder {
        private final double[] sum = new double[AXES.length];
        private int frames;

        /**
         * @param tagsCam camera-space tag positions of ONE cluster (4 tags best, 3 minimum)
         * @param ypr     per-tag yaw/pitch/roll in degrees, same order
         */
        public void add(List<double[]> tagsCam, List<double[]> ypr) {
            if (tagsCam.size() < 3 || ypr.size() != tagsCam.size()) return;
            double[] plane = HiveTargeting.fitNormal(tagsCam);
            if (plane == null) return;
            for (int a = 0; a < AXES.length; a++) {
                double err = 0;
                for (double[] o : ypr) {
                    double[] n = TagObservation.normalFromYpr(o[0], o[1], o[2], AXES[a]);
                    if (n == null) { err += 180; continue; }
                    double d = Math.abs(plane[0] * n[0] + plane[1] * n[1] + plane[2] * n[2]);   // sign-free: a plane has two sides
                    err += Math.toDegrees(Math.acos(Math.min(1, d)));
                }
                sum[a] += err / ypr.size();
            }
            frames++;
        }

        public int frames() { return frames; }

        public int bestIndex() { int b = 0; for (int a = 1; a < AXES.length; a++) if (sum[a] < sum[b]) b = a; return b; }

        public double meanErrorDeg(int axis) { return frames == 0 ? Double.NaN : sum[axis] / frames; }

        /** @return the axis if at least minFrames full clusters agree within maxErrDeg, else "" */
        public String accepted(int minFrames, double maxErrDeg) {
            if (frames < minFrames) return "";
            int b = bestIndex();
            return meanErrorDeg(b) <= maxErrDeg ? AXES[b] : "";
        }
    }

    // ------------------------------------------------------------------ latency
    /** Samples of a still tag's camera bearing (deg, + left) at the estimated capture time, plus the turret history. */
    public static final class LatencyFinder {
        private final List<double[]> cam = new ArrayList<double[]>();     // {captureEstSec, bearingDeg}
        private final List<double[]> turret = new ArrayList<double[]>();  // {timeSec, turretDeg}

        public void turret(double t, double deg) { if (Double.isFinite(deg)) turret.add(new double[]{t, deg}); }

        public void camera(double captureEstSec, double bearingDeg) { if (Double.isFinite(bearingDeg)) cam.add(new double[]{captureEstSec, bearingDeg}); }

        public int samples() { return cam.size(); }

        /** Turret motion seen during the samples, deg (a test needs real motion). */
        public double turretSpanDeg() {
            double lo = Double.POSITIVE_INFINITY, hi = Double.NEGATIVE_INFINITY;
            for (double[] q : turret) { lo = Math.min(lo, q[1]); hi = Math.max(hi, q[1]); }
            return hi - lo;
        }

        /** Extra latency (s) in [minSec, maxSec] that minimises the spread of bearing + turret(capture - L); NaN if not enough data. */
        public double bestExtraSec(double minSec, double maxSec, double stepSec) {
            if (cam.size() < 20 || turret.size() < 20 || turretSpanDeg() < 10) return Double.NaN;
            double best = Double.NaN, bestVar = Double.POSITIVE_INFINITY;
            for (double l = minSec; l <= maxSec + 1e-9; l += stepSec) {
                double s = 0, s2 = 0;
                int n = 0;
                for (double[] q : cam) {
                    double th = turretAt(q[0] - l);
                    if (!Double.isFinite(th)) continue;
                    double f = q[1] + th;
                    s += f; s2 += f * f; n++;
                }
                if (n < 15) continue;
                double var = s2 / n - (s / n) * (s / n);
                if (var < bestVar) { bestVar = var; best = l; }
            }
            return best;
        }

        private double turretAt(double t) {
            for (int i = 1; i < turret.size(); i++) {
                double[] a = turret.get(i - 1), b = turret.get(i);
                if (t >= a[0] && t <= b[0]) return b[0] - a[0] < 1e-9 ? a[1] : a[1] + (b[1] - a[1]) * (t - a[0]) / (b[0] - a[0]);
            }
            return Double.NaN;
        }
    }

    private VisionValidation() { }
}
