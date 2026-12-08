package org.firstinspires.ftc.teamcode.scoring;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Phase 3 R14: the multidimensional shooting surface from labelled trials (Setup 8), per ball type.
 *
 * <p>Each trial: distance, rpm, hood, compression, robot speed, outcome (MADE / LONG / SHORT / LEFT / RIGHT / MISS /
 * INVALID), optional measured miss distance along the line (+ long) and flight time. Two deliberately simple uses:
 * <ul>
 *   <li>{@link #support}/{@link #reliability}: kernel-weighted MADE fraction around a setting, and the minimum of it
 *       over a box around the setting = how FORGIVING that setting is (engineering confidence, not a probability).</li>
 *   <li>{@link #fit}: a physically sensible low-order model "distance reached = a + b*rpm + c*hood" by robust (Huber)
 *       least squares, using only MADE trials (reached = distance) and trials with a MEASURED miss distance - never
 *       from bare long/short labels. It needs at least {@link #MIN_FIT_POINTS} such trials and a real spread of rpm.</li>
 * </ul>
 * Nothing extrapolates: {@link #inHull} says whether a setting lies inside the tested ranges.
 */
public final class ShotSurface {
    public enum Outcome { MADE, LONG, SHORT, LEFT, RIGHT, MISS, INVALID }

    public static final class Trial {
        public final BallType type;
        public final double rangeIn, rpm, hood, compression, speedInPerSec;
        public final Outcome outcome;
        /** Measured miss along the line, inches (+ long), NaN = not measured. Flight time, s, NaN = not measured. */
        public final double missAlongIn, flightSec;

        public Trial(BallType type, double rangeIn, double rpm, double hood, double compression, double speedInPerSec, Outcome outcome, double missAlongIn, double flightSec) {
            this.type = type; this.rangeIn = rangeIn; this.rpm = rpm; this.hood = hood; this.compression = compression; this.speedInPerSec = speedInPerSec;
            this.outcome = outcome; this.missAlongIn = missAlongIn; this.flightSec = flightSec;
        }

        public String csv() {
            return String.format(Locale.US, "%s,%.1f,%.0f,%.4f,%.4f,%.1f,%s,%s,%s", type, rangeIn, rpm, hood, compression, speedInPerSec, outcome,
                    Double.isFinite(missAlongIn) ? String.format(Locale.US, "%.1f", missAlongIn) : "", Double.isFinite(flightSec) ? String.format(Locale.US, "%.3f", flightSec) : "");
        }
    }

    public static final int MIN_FIT_POINTS = 8;
    /** Kernel widths: how far apart two trials still "count" for each other. */
    public double rangeScaleIn = 12, rpmScale = 150, hoodScale = 0.03;
    /** Box half-widths for the forgiveness check (expected actuator/estimate error). */
    public double rpmTolerance = 75, hoodTolerance = 0.015, rangeTolerance = 4;
    /** Only stationary trials (slower than this) build the stationary surface. */
    public double stationarySpeedInPerSec = 3;

    private final List<Trial> trials = new ArrayList<Trial>();

    public void add(Trial t) { if (t != null && t.outcome != Outcome.INVALID) trials.add(t); }

    public List<Trial> trials() { return trials; }

    public int count(BallType type) { int n = 0; for (Trial t : trials) if (t.type == type) n++; return n; }

    /** Kernel weight of stationary trials around a setting (how much data backs it). */
    public double support(BallType type, double range, double rpm, double hood) {
        double s = 0;
        for (Trial t : trials) if (t.type == type && t.speedInPerSec <= stationarySpeedInPerSec) s += w(t, range, rpm, hood);
        return s;
    }

    /** Kernel-weighted MADE fraction at a setting; NaN with too little support. */
    public double madeFraction(BallType type, double range, double rpm, double hood) {
        double s = 0, m = 0;
        for (Trial t : trials) {
            if (t.type != type || t.speedInPerSec > stationarySpeedInPerSec) continue;
            double k = w(t, range, rpm, hood);
            s += k;
            if (t.outcome == Outcome.MADE) m += k;
        }
        return s >= 1.5 ? m / s : Double.NaN;
    }

    /** Forgiveness: the WORST made fraction over the tolerance box around the setting; NaN if any corner lacks data. */
    public double reliability(BallType type, double range, double rpm, double hood) {
        double worst = Double.POSITIVE_INFINITY;
        for (int i = -1; i <= 1; i += 2) for (int j = -1; j <= 1; j += 2) for (int k = -1; k <= 1; k += 2) {
            double f = madeFraction(type, range + k * rangeTolerance, rpm + i * rpmTolerance, hood + j * hoodTolerance);
            if (Double.isNaN(f)) return Double.NaN;
            worst = Math.min(worst, f);
        }
        double c = madeFraction(type, range, rpm, hood);
        return Double.isNaN(c) ? Double.NaN : Math.min(worst, c);
    }

    /** Inside the tested ranges of distance, rpm and hood for this ball (no extrapolation). */
    public boolean inHull(BallType type, double range, double rpm, double hood) {
        double r0 = Double.POSITIVE_INFINITY, r1 = Double.NEGATIVE_INFINITY, p0 = r0, p1 = r1, h0 = r0, h1 = r1;
        for (Trial t : trials) {
            if (t.type != type) continue;
            r0 = Math.min(r0, t.rangeIn); r1 = Math.max(r1, t.rangeIn);
            p0 = Math.min(p0, t.rpm); p1 = Math.max(p1, t.rpm);
            h0 = Math.min(h0, t.hood); h1 = Math.max(h1, t.hood);
        }
        return range >= r0 - rangeTolerance && range <= r1 + rangeTolerance && rpm >= p0 && rpm <= p1 && hood >= h0 - 1e-9 && hood <= h1 + 1e-9;
    }

    /** Mean measured flight time near this distance; NaN if none measured. */
    public double flightSec(BallType type, double range) {
        double s = 0, n = 0;
        for (Trial t : trials) if (t.type == type && Double.isFinite(t.flightSec) && Math.abs(t.rangeIn - range) <= rangeScaleIn) { s += t.flightSec; n++; }
        return n > 0 ? s / n : Double.NaN;
    }

    /** reached = a + b*rpm + c*hood. */
    public static final class Fit {
        public double a = Double.NaN, b = Double.NaN, c = Double.NaN, rmsIn = Double.NaN;
        public int points;
        public boolean usable() { return points >= MIN_FIT_POINTS && Double.isFinite(b) && b > 0 && Double.isFinite(rmsIn); }
        /** rpm that reaches this distance at this hood; NaN if not usable. */
        public double rpmFor(double range, double hood) { return usable() ? (range - a - c * hood) / b : Double.NaN; }
        public String describe() { return usable() ? String.format(Locale.US, "reach = %.1f + %.4f*rpm + %.1f*hood (rms %.1f in, %d pts)", a, b, c, rmsIn, points) : "not enough measured trials (" + points + ")"; }
    }

    public Fit fit(BallType type) {
        List<double[]> pts = new ArrayList<double[]>();
        double pMin = Double.POSITIVE_INFINITY, pMax = Double.NEGATIVE_INFINITY;
        for (Trial t : trials) {
            if (t.type != type || t.speedInPerSec > stationarySpeedInPerSec) continue;
            double reached = t.outcome == Outcome.MADE ? t.rangeIn : Double.isFinite(t.missAlongIn) ? t.rangeIn + t.missAlongIn : Double.NaN;
            if (!Double.isFinite(reached)) continue;
            pts.add(new double[]{t.rpm, t.hood, reached});
            pMin = Math.min(pMin, t.rpm); pMax = Math.max(pMax, t.rpm);
        }
        Fit f = new Fit();
        f.points = pts.size();
        if (pts.size() < MIN_FIT_POINTS || pMax - pMin < 200) return f;
        double[] wts = new double[pts.size()];
        java.util.Arrays.fill(wts, 1);
        double[] beta = null;
        for (int it = 0; it < 6; it++) {
            beta = wls(pts, wts);
            if (beta == null) return f;
            // Huber reweighting at 3 in first, then Tukey biweight (gross outliers, e.g. a bounce, get weight 0).
            for (int i = 0; i < pts.size(); i++) {
                double[] q = pts.get(i);
                double res = Math.abs(q[2] - (beta[0] + beta[1] * q[0] + beta[2] * q[1]));
                if (it < 2) wts[i] = res <= 3 ? 1 : 3 / res;
                else { double u = res / 9; wts[i] = u >= 1 ? 0 : (1 - u * u) * (1 - u * u); }
            }
        }
        double ss = 0, ws = 0;
        for (int i = 0; i < pts.size(); i++) { double[] q = pts.get(i); double res = q[2] - (beta[0] + beta[1] * q[0] + beta[2] * q[1]); ss += wts[i] * res * res; ws += wts[i]; }
        f.a = beta[0]; f.b = beta[1]; f.c = beta[2];
        f.rmsIn = ws > 0 ? Math.sqrt(ss / ws) : Double.NaN;
        return f;
    }

    /** Weighted least squares for [1, rpm, hood]; the hood column is dropped (c = 0) if it never varied. */
    private static double[] wls(List<double[]> pts, double[] w) {
        double hMin = Double.POSITIVE_INFINITY, hMax = Double.NEGATIVE_INFINITY;
        for (double[] q : pts) { hMin = Math.min(hMin, q[1]); hMax = Math.max(hMax, q[1]); }
        boolean hoodVaries = hMax - hMin > 0.005;
        int n = hoodVaries ? 3 : 2;
        double[][] m = new double[n][n + 1];
        for (int i = 0; i < pts.size(); i++) {
            double[] q = pts.get(i);
            double[] x = hoodVaries ? new double[]{1, q[0], q[1]} : new double[]{1, q[0]};
            for (int r = 0; r < n; r++) { for (int c = 0; c < n; c++) m[r][c] += w[i] * x[r] * x[c]; m[r][n] += w[i] * x[r] * q[2]; }
        }
        for (int c = 0; c < n; c++) {   // Gaussian elimination with partial pivoting
            int p = c;
            for (int r = c + 1; r < n; r++) if (Math.abs(m[r][c]) > Math.abs(m[p][c])) p = r;
            double[] tmp = m[c]; m[c] = m[p]; m[p] = tmp;
            if (Math.abs(m[c][c]) < 1e-12) return null;
            for (int r = 0; r < n; r++) if (r != c) { double f = m[r][c] / m[c][c]; for (int k = c; k <= n; k++) m[r][k] -= f * m[c][k]; }
        }
        double[] b = new double[3];
        for (int i = 0; i < n; i++) b[i] = m[i][n] / m[i][i];
        return b;
    }

    private double w(Trial t, double range, double rpm, double hood) {
        double dr = (t.rangeIn - range) / rangeScaleIn, dp = (t.rpm - rpm) / rpmScale, dh = (t.hood - hood) / hoodScale;
        double d2 = dr * dr + dp * dp + dh * dh;
        return d2 > 9 ? 0 : Math.exp(-0.5 * d2);
    }

    // ------------------------------------------------------------------ storage
    public static final String FILE = "biobuzz_shot_trials.csv";

    public String toCsv() {
        StringBuilder b = new StringBuilder("# type,range_in,rpm,hood,compression,speed_in_s,outcome,miss_along_in,flight_s\n");
        for (Trial t : trials) b.append(t.csv()).append('\n');
        return b.toString();
    }

    public static ShotSurface fromCsv(String text) {
        ShotSurface s = new ShotSurface();
        if (text == null) return s;
        for (String line : text.split("\\r?\\n")) {
            if (line.startsWith("#") || line.trim().isEmpty()) continue;
            String[] v = line.split(",", -1);
            if (v.length < 9) continue;
            try {
                s.add(new Trial(BallType.valueOf(v[0].trim()), Double.parseDouble(v[1]), Double.parseDouble(v[2]), Double.parseDouble(v[3]), Double.parseDouble(v[4]),
                        Double.parseDouble(v[5]), Outcome.valueOf(v[6].trim()), v[7].isEmpty() ? Double.NaN : Double.parseDouble(v[7]), v[8].isEmpty() ? Double.NaN : Double.parseDouble(v[8])));
            } catch (IllegalArgumentException skip) { /* bad line */ }
        }
        return s;
    }
}
