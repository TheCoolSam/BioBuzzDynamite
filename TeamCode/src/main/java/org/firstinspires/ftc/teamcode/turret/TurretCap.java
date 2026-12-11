package org.firstinspires.ftc.teamcode.turret;

import java.util.Locale;

/**
 * Hard cap on how far the turret may ever turn from centre, deg each way. The battery is mounted on the turret
 * (Dec 2026), so the turret must never wind its wires: every OpMode that moves the turret stays inside this.
 *
 * <p>Starts at {@value #DEFAULT_DEG} deg in every OpMode, before anything is loaded, so an OpMode that never reads
 * the settings is still capped. The saved value (BIOBUZZ Tuning page 7, MatchSettings.turretCapDeg) replaces it
 * when the settings are loaded. Saved limits from tuning are used only where they are inside the cap.
 */
public final class TurretCap {
    public static final double DEFAULT_DEG = 100, MIN_DEG = 10, MAX_DEG = 180;
    private static volatile double capDeg = DEFAULT_DEG;

    private TurretCap() { }

    /** The cap, deg each way (positive). */
    public static double deg() { return capDeg; }

    /** Use this cap from now on (out-of-range or missing values give the default). */
    public static void set(double deg) { capDeg = valid(deg); }

    /** A saved value made safe: NaN or anything outside {@value #MIN_DEG}..{@value #MAX_DEG} becomes the default. */
    public static double valid(double deg) { return Double.isFinite(deg) && deg >= MIN_DEG && deg <= MAX_DEG ? deg : DEFAULT_DEG; }

    /** An angle limited to +-cap. */
    public static double clamp(double angleDeg) { return Math.max(-capDeg, Math.min(capDeg, angleDeg)); }

    /** A max-travel value (positive, deg) limited to the cap. */
    public static double limit(double travelDeg) { return Math.min(travelDeg, capDeg); }

    /**
     * Power that would push the turret further out past the cap is removed; power back toward the centre is kept.
     * @param plusIsLeft true if a positive power turns toward positive angles
     */
    public static double guard(double power, double angleDeg, boolean plusIsLeft) {
        if (!Double.isFinite(angleDeg) || !Double.isFinite(power)) return power;
        double toward = plusIsLeft ? power : -power;
        if (angleDeg >= capDeg && toward > 0) return 0;
        if (angleDeg <= -capDeg && toward < 0) return 0;
        return power;
    }

    public static String describe() {
        return String.format(Locale.US, "+-%.0f deg (battery on the turret%s)", capDeg, capDeg == DEFAULT_DEG ? "" : "; changed on BIOBUZZ Tuning page 7");
    }
}
