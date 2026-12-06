package org.firstinspires.ftc.teamcode.scoring;

import java.util.Locale;

/**
 * Driver 2's live corrections to the calibrated shot.
 *
 * <p>After each shot, driver 2 says what happened: LONG or SHORT nudges the flywheel speed for the
 * range band the robot is shooting from; LEFT or RIGHT nudges the turret aim for every shot. MADE
 * and MISS only count, so the hit rate is visible. The trims are small and bounded, are saved
 * between matches, and are also written to the shot log so the shot table can be re-fitted later.
 *
 * <p>One odd shot changes nothing. A correction needs {@link #AGREE} misses the same way in a row (for that range
 * band); a made shot or a miss the other way starts the count again.
 *
 * <p>Bands: NEAR below {@link #NEAR_MAX_IN}, MID up to {@link #MID_MAX_IN}, FAR beyond. A shot
 * that is consistently long only from far away is fixed far away, without touching near shots.
 */
public final class ShotTrim {
    public static final double NEAR_MAX_IN = 60.0;
    public static final double MID_MAX_IN = 100.0;
    /** One correction changes the flywheel speed by this fraction (2 %). */
    public static final double RPM_STEP = 0.02;
    /** Trims never exceed +/- this fraction of the calibrated speed (10 %). */
    public static final double RPM_LIMIT = 0.10;
    /** One correction turns the aim by this much (1 degree). */
    public static final double AIM_STEP_RAD = Math.toRadians(1.0);
    /** Misses in a row, the same way, before anything is corrected. */
    public static final int AGREE = 2;
    /** Aim trim never exceeds +/- 5 degrees. */
    public static final double AIM_LIMIT_RAD = Math.toRadians(5.0);

    public static final String[] BAND_NAMES = {"NEAR", "MID", "FAR"};

    private final double[] rpmFraction = new double[3];
    /** Misses in a row: one count per range band, then left/right. The sign is the correction they ask for. */
    private final int[] inARow = new int[4];
    private double aimRad;
    private int made, missed;
    private boolean dirty;

    public static int band(double rangeInches) {
        if (!Double.isFinite(rangeInches) || rangeInches < NEAR_MAX_IN) return 0;
        return rangeInches < MID_MAX_IN ? 1 : 2;
    }

    /** Multiplier for the calibrated flywheel speed at this range (1.0 = no trim). */
    public synchronized double rpmScale(double rangeInches) {
        return 1.0 + rpmFraction[band(rangeInches)];
    }

    /** Aim offset added to the calibrated bearing; positive turns the shot left (counter-clockwise). */
    public synchronized double aimRad() { return aimRad; }

    /** The last shot went over or too far: slow the flywheel for this band. */
    public synchronized void shotLong(double rangeInches) { nudgeRpm(band(rangeInches), -1); }

    /** The last shot fell short: speed the flywheel up for this band. */
    public synchronized void shotShort(double rangeInches) { nudgeRpm(band(rangeInches), +1); }

    /** The last shot landed right of the target: aim further left. */
    public synchronized void shotRight() { nudgeAim(+1); }

    /** The last shot landed left of the target: aim further right. */
    public synchronized void shotLeft() { nudgeAim(-1); }

    public synchronized void made() { made++; java.util.Arrays.fill(inARow, 0); }

    /** Missed, but nobody saw where: only counted. LONG, SHORT, LEFT and RIGHT already count as a miss. */
    public synchronized void missed() { missed++; }

    public synchronized void reset() {
        for (int i = 0; i < 3; i++) rpmFraction[i] = 0;
        aimRad = 0;
        java.util.Arrays.fill(inARow, 0);
        dirty = true;
    }

    /** Sets stored values (from the saved file); out-of-range values are clamped. */
    public synchronized void restore(double near, double mid, double far, double aim) {
        rpmFraction[0] = clamp(near, RPM_LIMIT);
        rpmFraction[1] = clamp(mid, RPM_LIMIT);
        rpmFraction[2] = clamp(far, RPM_LIMIT);
        aimRad = clamp(aim, AIM_LIMIT_RAD);
    }

    public synchronized double rpmFraction(int band) { return rpmFraction[band]; }

    public synchronized int madeCount() { return made; }

    public synchronized int missedCount() { return missed; }

    /** True once since the last call when a trim changed and should be saved. */
    public synchronized boolean takeDirty() {
        boolean was = dirty;
        dirty = false;
        return was;
    }

    public synchronized String describe() {
        int total = made + missed;
        return String.format(Locale.US, "speed NEAR %+.1f%% MID %+.1f%% FAR %+.1f%% | aim %+.1f deg | made %d/%d%s",
                rpmFraction[0] * 100, rpmFraction[1] * 100, rpmFraction[2] * 100, Math.toDegrees(aimRad),
                made, total, total > 0 ? String.format(Locale.US, " (%.0f%%)", 100.0 * made / total) : "");
    }

    /** Counts a miss; true when enough in a row agree. */
    private boolean agreed(int i, int sign) {
        missed++;
        inARow[i] = inARow[i] * sign > 0 ? inARow[i] + sign : sign;
        if (Math.abs(inARow[i]) < AGREE) return false;
        inARow[i] = 0;
        return true;
    }

    private void nudgeRpm(int band, int sign) {
        if (!agreed(band, sign)) return;
        rpmFraction[band] = clamp(rpmFraction[band] + sign * RPM_STEP, RPM_LIMIT);
        dirty = true;
    }

    private void nudgeAim(int sign) {
        if (!agreed(3, sign)) return;
        aimRad = clamp(aimRad + sign * AIM_STEP_RAD, AIM_LIMIT_RAD);
        dirty = true;
    }

    private static double clamp(double v, double limit) {
        if (!Double.isFinite(v)) return 0;
        return Math.max(-limit, Math.min(limit, v));
    }
}
