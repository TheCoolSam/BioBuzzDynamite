package org.firstinspires.ftc.teamcode.robot;

import java.io.IOException;
import java.io.StringReader;
import java.util.Locale;
import java.util.Properties;

/**
 * Robot-centric driving for BIOBUZZ Match (R02). Pure logic: sticks in, the three drive axes out. The DRIVER owns
 * the chassis; everything here yields to the driver at once.
 *
 * <ul>
 *   <li>Deadband and expo shaping, precision (L1) scale, optional translation acceleration limit (stopping is never
 *       delayed), optional battery compensation (off by default; only ever scales DOWN to the nominal-voltage feel).</li>
 *   <li><b>Chassis assist</b> (turning to keep the HIVE inside the turret's reach) needs an EXPLICIT, HELD assist
 *       modifier ({@link Prefs#assistButton}). The shoot button alone NEVER turns the chassis. Any right-stick
 *       deflection past {@link Prefs#overrideStick} cancels it immediately, it fades out while the driver translates
 *       hard, it is bounded and its rate of change is limited.</li>
 * </ul>
 * Saved preferences: {@link Prefs#FILE} on the Control Hub (text, with a revision).
 */
public final class DriverControls {
    /** Driver preferences, saved. */
    public static final class Prefs {
        public static final int REVISION = 1;
        public static final String FILE = "biobuzz_driver_prefs.txt";
        public int revision = REVISION;
        public double deadband = 0.05, expo = 0.0, precisionScale = 0.45;
        /** Translation acceleration limit, full-stick per second (0 = off). Stopping is always immediate. */
        public double translateSlewPerSec = 0;
        /** Scale drive power by nominal / battery volts (never above 1). Off by default. */
        public boolean batteryCompensation;
        public double nominalVolts = 12.5;
        /** Assist: which held button authorizes it (RIGHT_STICK_BUTTON, TOUCHPAD, NONE = assist never). */
        public String assistButton = "RIGHT_STICK_BUTTON";
        /** Right stick deflection that cancels the assist (bigger than the deadband: clicking R3 deflects a little). */
        public double overrideStick = 0.2;
        /** Assist turn power limit, slew (power per second) and its fade with translation (fully off at this stick). */
        public double assistMaxPower = 0.3, assistSlewPerSec = 1.5, assistFadeTranslation = 0.8;
        /** Turn power per deg/s requested by the turret system (until the chassis turn rate is measured). */
        public double assistPowerPerDegPerSec = 1.0 / 360;
        public boolean headingHoldDefault = true;
        /** Rumble on/off for the driver (driver 2 always gets the e-stop buzz). */
        public boolean rumble = true;

        public String toText() {
            return String.format(Locale.US, "# Driver preferences\nrevision=%d\ndeadband=%s\nexpo=%s\nprecisionScale=%s\ntranslateSlewPerSec=%s\nbatteryCompensation=%s\n"
                            + "nominalVolts=%s\nassistButton=%s\noverrideStick=%s\nassistMaxPower=%s\nassistSlewPerSec=%s\nassistFadeTranslation=%s\n"
                            + "assistPowerPerDegPerSec=%s\nheadingHoldDefault=%s\nrumble=%s\n",
                    revision, deadband, expo, precisionScale, translateSlewPerSec, batteryCompensation, nominalVolts, assistButton, overrideStick,
                    assistMaxPower, assistSlewPerSec, assistFadeTranslation, assistPowerPerDegPerSec, headingHoldDefault, rumble);
        }

        /** Bad or missing values fall back to the defaults (these are preferences, not calibration). */
        public static Prefs fromText(String text) {
            Prefs p = new Prefs();
            if (text == null) return p;
            Properties q = new Properties();
            try { q.load(new StringReader(text)); } catch (IOException | IllegalArgumentException e) { return p; }
            if ((int) num(q, "revision", 0) != REVISION) return p;
            p.deadband = clamp(num(q, "deadband", p.deadband), 0, 0.3);
            p.expo = clamp(num(q, "expo", p.expo), 0, 1);
            p.precisionScale = clamp(num(q, "precisionScale", p.precisionScale), 0.1, 1);
            p.translateSlewPerSec = clamp(num(q, "translateSlewPerSec", 0), 0, 50);
            p.batteryCompensation = Boolean.parseBoolean(q.getProperty("batteryCompensation", "false").trim());
            p.nominalVolts = clamp(num(q, "nominalVolts", p.nominalVolts), 10, 14);
            String b = q.getProperty("assistButton", p.assistButton).trim();
            if (b.equals("RIGHT_STICK_BUTTON") || b.equals("TOUCHPAD") || b.equals("NONE")) p.assistButton = b;
            p.overrideStick = clamp(num(q, "overrideStick", p.overrideStick), 0.05, 0.6);
            p.assistMaxPower = clamp(num(q, "assistMaxPower", p.assistMaxPower), 0, 0.6);
            p.assistSlewPerSec = clamp(num(q, "assistSlewPerSec", p.assistSlewPerSec), 0.1, 10);
            p.assistFadeTranslation = clamp(num(q, "assistFadeTranslation", p.assistFadeTranslation), 0.2, 1.5);
            p.assistPowerPerDegPerSec = clamp(num(q, "assistPowerPerDegPerSec", p.assistPowerPerDegPerSec), 0, 0.02);
            p.headingHoldDefault = !"false".equalsIgnoreCase(q.getProperty("headingHoldDefault", "true").trim());
            p.rumble = !"false".equalsIgnoreCase(q.getProperty("rumble", "true").trim());
            return p;
        }
    }

    public static final class Input {
        /** Raw sticks: + forward, + left (strafe), + left turn (already sign-fixed by the caller). */
        public double forward, left, turn;
        public boolean precision, assistButtonHeld;
        /** Turn the turret system asks for, deg/s (+ left); 0 = none. */
        public double assistDegPerSec;
        /** Heading-hold correction to use when the driver is not turning (NaN/0 = none). */
        public double holdTurn;
        public double batteryVolts = Double.NaN;
        public double dt = 0.02;
    }

    public static final class Output {
        public double forward, left, turn;
        /** Scale for all four wheel powers (precision x battery). */
        public double scale = 1;
        public boolean assisting, driverTurning, assistCancelled;
        public String status = "";
    }

    private final Prefs p;
    private double fwdApplied, leftApplied, assistApplied;

    public DriverControls(Prefs p) { this.p = p; }

    public Prefs prefs() { return p; }

    /** Deadband (rescaled so output starts at 0) then expo: (1-e)x + e x^3. */
    public double shape(double v) {
        if (!Double.isFinite(v)) return 0;
        double a = Math.abs(v);
        if (a <= p.deadband) return 0;
        double m = Math.min(1, (a - p.deadband) / (1 - p.deadband));
        return Math.signum(v) * ((1 - p.expo) * m + p.expo * m * m * m);
    }

    /** Is the assist modifier part of this robot's controls at all? */
    public boolean assistAvailable() { return !"NONE".equals(p.assistButton); }

    public Output update(Input in) {
        Output o = new Output();
        double dt = Math.max(0, Math.min(0.1, in.dt));
        double f = shape(in.forward), l = shape(in.left);
        double rawTurn = Double.isFinite(in.turn) ? in.turn : 0;
        double t = shape(rawTurn);
        o.driverTurning = t != 0;
        // Translation slew (acceleration only; a smaller command or a reversal is applied at once).
        fwdApplied = slew(fwdApplied, f, p.translateSlewPerSec * dt);
        leftApplied = slew(leftApplied, l, p.translateSlewPerSec * dt);
        o.forward = fwdApplied;
        o.left = leftApplied;
        // Chassis assist: explicit held modifier, right stick inside the override band, not translating hard.
        boolean authorized = assistAvailable() && in.assistButtonHeld;
        boolean override = Math.abs(rawTurn) > p.overrideStick;
        double translation = Math.min(1, Math.hypot(f, l));
        double fade = Math.max(0, 1 - translation / p.assistFadeTranslation);
        double wanted = 0;
        if (authorized && !override && Double.isFinite(in.assistDegPerSec)) {
            wanted = clamp(in.assistDegPerSec * p.assistPowerPerDegPerSec, -p.assistMaxPower, p.assistMaxPower) * fade;
        }
        o.assistCancelled = authorized && override;
        // Assist ramps in (slew) and drops out at once; it is never applied while the driver turns.
        if (wanted == 0 || override || Math.signum(wanted) != Math.signum(assistApplied)) assistApplied = 0;
        if (wanted != 0) assistApplied = slew(assistApplied, wanted, p.assistSlewPerSec * dt);
        if (o.driverTurning) o.turn = t;
        else if (assistApplied != 0) { o.turn = assistApplied; o.assisting = true; }
        else o.turn = Double.isFinite(in.holdTurn) ? in.holdTurn : 0;
        double scale = in.precision ? p.precisionScale : 1;
        if (p.batteryCompensation && Double.isFinite(in.batteryVolts) && in.batteryVolts > 6) scale *= Math.min(1, p.nominalVolts / in.batteryVolts);
        o.scale = scale;
        if (o.assisting) o.turn /= scale;   // the assist power is absolute, not scaled by precision
        o.status = o.assisting ? String.format(Locale.US, "CHASSIS ASSIST %.2f", assistApplied)
                : o.assistCancelled ? "assist cancelled: you are turning" : authorized ? "assist held: no turn needed" : "";
        return o;
    }

    private static double slew(double from, double to, double step) {
        if (step <= 0) return to;
        if (Math.abs(to) <= Math.abs(from) && Math.signum(to) == Math.signum(from) || Math.signum(to) != Math.signum(from) && from != 0) return to;
        return from + clamp(to - from, -step, step);
    }

    static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }

    private static double num(Properties p, String k, double f) {
        try { double v = Double.parseDouble(p.getProperty(k, "").trim()); return Double.isFinite(v) ? v : f; } catch (NumberFormatException e) { return f; }
    }
}
