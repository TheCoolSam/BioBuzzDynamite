package org.firstinspires.ftc.teamcode.turret;

import java.io.IOException;
import java.io.StringReader;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Properties;

/**
 * Calibration for the CONTINUOUS (CR) turret pinion with an AndyMark HexBore absolute encoder (am-5200) on the turret,
 * read through its absolute ANALOG output. Pure logic, saved as text. Measured in "Dec 8 CR Turret Cal (not used by Match)".
 *
 * <p>The encoder's analog output covers one encoder turn in about 0..1 V (AndyMark spec "0 -> ~1V"), then jumps back
 * to 0. This calibration only accepts a mounting where that jump is OUTSIDE the turret's travel: the whole travel must
 * fit in one smooth, one-way voltage range. Then the reading is absolute (power up anywhere, nothing to count) and
 * angle is a straight line in volts. A travel that crosses the jump is refused, never unwrapped: re-clock the encoder
 * (turret straight = about half scale) instead.
 *
 * <p>Angles are turret degrees, + = left (CCW from above), 0 = straight ahead.
 */
public final class EncoderTurretCalibration implements TurretAngleMap {
    public static final int REVISION = 1;
    /** AndyMark: absolute analog about 0..1 V per encoder turn. Used only for plausibility checks. */
    public static final double NOMINAL_FULL_SCALE_VOLTS = 1.0;
    /** The travel may use at most this share of one encoder turn, so the jump stays clear of it. */
    public static final double MAX_SPAN_OF_TURN = 0.92;
    /** Keep the ends this far from 0 V and from full scale. */
    public static final double EDGE_VOLTS = 0.03;

    public int revision = REVISION;
    /** Volts with the turret straight ahead. */
    public double zeroVolts = Double.NaN;
    /** Turret degrees per volt, SIGNED: + means volts rising = turning left. */
    public double degPerVolt = Double.NaN;
    /** Volts at the two physical ends of the turret's travel (hard stops or cable limit), measured. */
    public double endVoltsA = Double.NaN, endVoltsB = Double.NaN;
    /** Soft limits, turret degrees. Nothing is ever aimed past them. */
    public double minDeg = Double.NaN, maxDeg = Double.NaN;
    /** CR power sign that turns the turret LEFT: +1 or -1. */
    public int powerSign;
    /** Closed-loop gains: power per degree of error, power per deg/s of speed (damping). */
    public double kP = 0.012, kD = 0.0006;
    /** Smallest power that moves the turret (friction), and the most power ever sent. */
    public double minPower = 0.06, maxPower = 0.6;
    /** Close enough, degrees. */
    public double toleranceDeg = 1.0;
    /** The known angle used for the scale (protractor), for the record. */
    public double referenceDeg = Double.NaN;
    /** Passed the closed-loop check on the last page of the setup. */
    public boolean verified;

    public List<String> problems() {
        List<String> p = new ArrayList<String>();
        if (revision != REVISION) p.add("old or missing calibration (revision " + revision + ")");
        if (!Double.isFinite(endVoltsA) || !Double.isFinite(endVoltsB)) { p.add("ends of travel not measured"); return p; }
        double lo = minVolts(), hi = maxVolts();
        if (lo < EDGE_VOLTS || hi > NOMINAL_FULL_SCALE_VOLTS * 1.1 - EDGE_VOLTS) p.add("an end is at the encoder's jump: re-clock the encoder (turret straight = about half scale)");
        if (hi - lo > MAX_SPAN_OF_TURN * NOMINAL_FULL_SCALE_VOLTS) p.add(String.format(Locale.US, "travel uses %.2f V of a ~1 V encoder turn: gear the encoder slower", hi - lo));
        if (hi - lo < 0.05) p.add("ends are almost the same voltage: is the encoder turning with the turret?");
        if (!Double.isFinite(zeroVolts)) p.add("straight-ahead (zero) not set");
        else if (zeroVolts <= lo || zeroVolts >= hi) p.add("zero is not between the two ends");
        if (!Double.isFinite(degPerVolt) || degPerVolt == 0) p.add("scale not measured");
        else if (Math.abs(degPerVolt) < 150 || Math.abs(degPerVolt) > 2500) p.add(String.format(Locale.US, "scale %.0f deg/V is not believable: check the reference angle", degPerVolt));
        if (!(minDeg < 0 && maxDeg > 0)) p.add("soft limits not set");
        else if (p.isEmpty()) {
            double a = angleAtVolts(endVoltsA), b = angleAtVolts(endVoltsB);
            if (minDeg < Math.min(a, b) || maxDeg > Math.max(a, b)) p.add("soft limits go past the measured ends");
        }
        if (powerSign != 1 && powerSign != -1) p.add("power direction not measured");
        if (!(kP > 0) || !(kD >= 0)) p.add("gains not set");
        if (!(minPower >= 0 && minPower <= 0.3)) p.add("friction power out of range");
        if (!(maxPower > minPower && maxPower <= 1)) p.add("max power out of range");
        if (!(toleranceDeg > 0 && toleranceDeg <= 5)) p.add("tolerance out of range");
        return p;
    }

    @Override public boolean usable() { return problems().isEmpty(); }

    @Override public double minVolts() { return Math.min(endVoltsA, endVoltsB); }

    @Override public double maxVolts() { return Math.max(endVoltsA, endVoltsB); }

    @Override public double angleAtVolts(double volts) { return (volts - zeroVolts) * degPerVolt; }

    public double voltsAtAngle(double deg) { return zeroVolts + deg / degPerVolt; }

    /** Encoder turns per turret turn implied by the measured scale (nominal 1 V per encoder turn). */
    public double impliedEncoderRatio() { return 360.0 / (NOMINAL_FULL_SCALE_VOLTS * Math.abs(degPerVolt)); }

    /** Degrees between the two measured ends. */
    public double travelDeg() { return Math.abs(angleAtVolts(endVoltsA) - angleAtVolts(endVoltsB)); }

    public String toText() {
        return "# CR turret + AndyMark absolute encoder calibration\n"
                + "revision=" + revision + "\nzeroVolts=" + zeroVolts + "\ndegPerVolt=" + degPerVolt
                + "\nendVoltsA=" + endVoltsA + "\nendVoltsB=" + endVoltsB + "\nminDeg=" + minDeg + "\nmaxDeg=" + maxDeg
                + "\npowerSign=" + powerSign + "\nkP=" + kP + "\nkD=" + kD + "\nminPower=" + minPower + "\nmaxPower=" + maxPower
                + "\ntoleranceDeg=" + toleranceDeg + "\nreferenceDeg=" + referenceDeg + "\nverified=" + verified + "\n";
    }

    public static EncoderTurretCalibration fromText(String text) {
        EncoderTurretCalibration c = new EncoderTurretCalibration();
        c.revision = 0;
        if (text == null) return c;
        Properties p = new Properties();
        try { p.load(new StringReader(text)); } catch (IOException | IllegalArgumentException e) { return c; }
        c.revision = (int) num(p, "revision", 0);
        c.zeroVolts = num(p, "zeroVolts", Double.NaN);
        c.degPerVolt = num(p, "degPerVolt", Double.NaN);
        c.endVoltsA = num(p, "endVoltsA", Double.NaN);
        c.endVoltsB = num(p, "endVoltsB", Double.NaN);
        c.minDeg = num(p, "minDeg", Double.NaN);
        c.maxDeg = num(p, "maxDeg", Double.NaN);
        c.powerSign = (int) num(p, "powerSign", 0);
        c.kP = num(p, "kP", c.kP);
        c.kD = num(p, "kD", c.kD);
        c.minPower = num(p, "minPower", c.minPower);
        c.maxPower = num(p, "maxPower", c.maxPower);
        c.toleranceDeg = num(p, "toleranceDeg", c.toleranceDeg);
        c.referenceDeg = num(p, "referenceDeg", Double.NaN);
        c.verified = Boolean.parseBoolean(p.getProperty("verified"));
        return c;
    }

    private static double num(Properties p, String key, double fallback) {
        try {
            double v = Double.parseDouble(p.getProperty(key, ""));
            return Double.isFinite(v) ? v : fallback;
        } catch (NumberFormatException e) { return fallback; }
    }
}
