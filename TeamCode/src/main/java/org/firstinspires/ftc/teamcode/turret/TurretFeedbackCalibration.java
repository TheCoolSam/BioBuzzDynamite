package org.firstinspires.ftc.teamcode.turret;

import java.io.IOException;
import java.io.StringReader;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Properties;

/**
 * Measured calibration for the turret pinion (Axon MAX MK2 in Servo Mode) and its 4th-wire analog feedback.
 * Pure logic, saved as text with a revision number. Nothing here is a guessed constant: every number comes
 * from the "Turret Feedback Calibration" OpMode, and {@link #problems()} refuses a table that does not
 * make sense.
 *
 * <p><b>Why a table.</b> Axon does not publish the feedback voltage-to-angle transfer
 * (docs.axon-robotics.com/servos/analog-output says "Docs coming soon"). So the calibration steps the servo
 * through its command range, waits for the voltage to settle at each step, and records (command, volts).
 * Between points the angle is interpolated.
 *
 * <p><b>Units.</b> The table maps volts to the servo COMMAND (0..1). The turret angle is then
 * {@code (command - zeroCommand) * turretDegPerCommand}, where {@code turretDegPerCommand} is MEASURED by lining
 * the turret up with two marks a known angle apart. That one measurement contains the servo's real degrees per
 * command and the real gear ratio, so neither the 350/360 deg servo spec nor the 2.5:1 ratio is assumed. The
 * gear ratio is reported (from the nominal servo range) only as a cross-check.
 *
 * <p><b>Wrap.</b> If the feedback voltage wraps (jumps from high to low) inside the commanded range, the reading
 * is ambiguous at power-up. The calibration is then rejected with instructions; it is never silently unwrapped.
 */
public final class TurretFeedbackCalibration implements TurretAngleMap {
    public static final int REVISION = 1;
    /** Nominal Axon MAX MK2 servo-mode range, only for the gear-ratio cross-check (goBILDA lists 350 deg). */
    public static final double NOMINAL_SERVO_DEG_PER_COMMAND = 350.0;
    public static final int MIN_POINTS = 5;

    public int revision = REVISION;
    /** Table, sorted by command. */
    public final List<double[]> points = new ArrayList<double[]>();   // {command, volts}
    /** Servo command with the turret pointing straight forward. */
    public double zeroCommand = Double.NaN;
    /** Measured turret degrees per unit of servo command (+ = turret turns LEFT/CCW as the command rises). */
    public double turretDegPerCommand = Double.NaN;
    /** Soft limits, turret degrees (+ = left). Must be inside what the commanded range can reach. */
    public double minDeg = Double.NaN, maxDeg = Double.NaN;
    /** Reference angle used to measure turretDegPerCommand, for the report. */
    public double referenceDeg = Double.NaN;
    /** Spread of volts when returning to the same command (repeatability check), volts. */
    public double repeatVolts = Double.NaN;
    /** Operator confirmed direction, limits and repeatability. Competition closed-loop needs this. */
    public boolean verified;

    public void addPoint(double command, double volts) {
        points.add(new double[]{command, volts});
        java.util.Collections.sort(points, (a, b) -> Double.compare(a[0], b[0]));
    }

    /** Empty when usable. Otherwise what is wrong, in words a student can act on. */
    public List<String> problems() {
        List<String> p = new ArrayList<String>();
        if (revision != REVISION) p.add("calibration revision " + revision + " is not " + REVISION + ": run Turret Feedback Calibration again");
        if (points.size() < MIN_POINTS) p.add("fewer than " + MIN_POINTS + " feedback points recorded");
        int dir = 0;
        for (int i = 1; i < points.size(); i++) {
            double dv = points.get(i)[1] - points.get(i - 1)[1];
            double dc = points.get(i)[0] - points.get(i - 1)[0];
            if (!(dc > 0)) { p.add("two points have the same command"); break; }
            int d = dv > 0 ? 1 : dv < 0 ? -1 : 0;
            if (d == 0) { p.add("feedback did not change between two points (wire unplugged or servo not moving?)"); break; }
            if (dir == 0) dir = d;
            else if (d != dir) {
                p.add("feedback voltage reverses or wraps inside the travel: set the servo's limits with the Axon programmer "
                        + "or re-index the horn so the reading does not wrap, then calibrate again");
                break;
            }
        }
        for (double[] pt : points) if (!(pt[0] >= 0 && pt[0] <= 1) || !Double.isFinite(pt[1])) { p.add("a point is out of range"); break; }
        if (!Double.isFinite(zeroCommand) || zeroCommand < 0 || zeroCommand > 1) p.add("straight-forward (zero) not recorded");
        if (!Double.isFinite(turretDegPerCommand) || Math.abs(turretDegPerCommand) < 20 || Math.abs(turretDegPerCommand) > 720)
            p.add("turret degrees per servo command not measured (mark check)");
        if (!(minDeg < 0 && maxDeg > 0)) p.add("soft limits not set");
        else if (Double.isFinite(turretDegPerCommand) && Double.isFinite(zeroCommand) && !points.isEmpty()) {
            double a = angleAtCommand(points.get(0)[0]), b = angleAtCommand(points.get(points.size() - 1)[0]);
            double lo = Math.min(a, b), hi = Math.max(a, b);
            if (minDeg < lo - 0.01 || maxDeg > hi + 0.01)
                p.add(String.format(Locale.US, "soft limits %.0f..%.0f deg are outside the calibrated range %.0f..%.0f deg", minDeg, maxDeg, lo, hi));
        }
        return p;
    }

    @Override public boolean usable() { return problems().isEmpty(); }

    @Override public double angleAtVolts(double volts) {
        double c = commandAtVolts(volts);
        return Double.isFinite(c) ? angleAtCommand(c) : Double.NaN;
    }

    /** Turret degrees for a servo command. */
    public double angleAtCommand(double command) { return (command - zeroCommand) * turretDegPerCommand; }

    /** Servo command for a turret angle (not clamped). */
    public double commandAtAngle(double deg) { return zeroCommand + deg / turretDegPerCommand; }

    /** Servo command the feedback voltage says the servo is at, NaN outside the table. */
    public double commandAtVolts(double volts) {
        if (points.size() < 2 || !Double.isFinite(volts)) return Double.NaN;
        for (int i = 1; i < points.size(); i++) {
            double[] a = points.get(i - 1), b = points.get(i);
            double lo = Math.min(a[1], b[1]), hi = Math.max(a[1], b[1]);
            if (volts >= lo && volts <= hi && hi > lo) return a[0] + (volts - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
        }
        return Double.NaN;
    }

    /** Lowest and highest volts in the table. */
    @Override public double minVolts() { double m = Double.POSITIVE_INFINITY; for (double[] p : points) m = Math.min(m, p[1]); return m; }
    @Override public double maxVolts() { double m = Double.NEGATIVE_INFINITY; for (double[] p : points) m = Math.max(m, p[1]); return m; }

    /** Servo turns per turret turn implied by the measurement and the NOMINAL servo range (cross-check only). */
    public double impliedGearRatio() { return NOMINAL_SERVO_DEG_PER_COMMAND / Math.abs(turretDegPerCommand); }

    /** Whole turret travel the commanded servo range can reach, degrees. */
    public double reachableTravelDeg() { return Math.abs(turretDegPerCommand); }

    public String toText() {
        StringBuilder b = new StringBuilder("# Turret feedback calibration (Axon MAX MK2 4th wire)\n");
        b.append("revision=").append(revision).append('\n');
        b.append("zeroCommand=").append(zeroCommand).append('\n');
        b.append("turretDegPerCommand=").append(turretDegPerCommand).append('\n');
        b.append("minDeg=").append(minDeg).append('\n').append("maxDeg=").append(maxDeg).append('\n');
        b.append("referenceDeg=").append(referenceDeg).append('\n');
        b.append("repeatVolts=").append(repeatVolts).append('\n');
        b.append("verified=").append(verified).append('\n');
        StringBuilder pts = new StringBuilder();
        for (double[] p : points) pts.append(pts.length() == 0 ? "" : ";").append(p[0]).append(',').append(p[1]);
        b.append("points=").append(pts).append('\n');
        return b.toString();
    }

    /** Parses saved text; missing or broken text gives an empty (unusable) calibration, never an exception. */
    public static TurretFeedbackCalibration fromText(String text) {
        TurretFeedbackCalibration c = new TurretFeedbackCalibration();
        c.revision = 0;
        if (text == null) return c;
        Properties p = new Properties();
        try { p.load(new StringReader(text)); } catch (IOException | IllegalArgumentException e) { return c; }
        c.revision = (int) num(p, "revision", 0);
        c.zeroCommand = num(p, "zeroCommand", Double.NaN);
        c.turretDegPerCommand = num(p, "turretDegPerCommand", Double.NaN);
        c.minDeg = num(p, "minDeg", Double.NaN);
        c.maxDeg = num(p, "maxDeg", Double.NaN);
        c.referenceDeg = num(p, "referenceDeg", Double.NaN);
        c.repeatVolts = num(p, "repeatVolts", Double.NaN);
        c.verified = Boolean.parseBoolean(p.getProperty("verified"));
        String pts = p.getProperty("points", "");
        for (String s : pts.split(";")) {
            String[] xy = s.split(",");
            if (xy.length != 2) continue;
            try { c.addPoint(Double.parseDouble(xy[0].trim()), Double.parseDouble(xy[1].trim())); } catch (NumberFormatException ignored) { }
        }
        return c;
    }

    private static double num(Properties p, String key, double fallback) {
        try {
            double v = Double.parseDouble(p.getProperty(key, ""));
            return Double.isFinite(v) ? v : fallback;
        } catch (NumberFormatException e) { return fallback; }
    }
}
