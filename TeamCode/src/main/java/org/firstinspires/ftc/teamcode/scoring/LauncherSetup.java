package org.firstinspires.ftc.teamcode.scoring;

import java.util.Locale;

/**
 * Hood and compression servo maps built from two measured endpoints each, plus the launcher release
 * geometry. Pure logic.
 *
 * <p>The robot has no hood/compression feedback wires, so "physical" hood pitch and compression gap come
 * from the servo command through these maps:
 * <ul>
 *   <li>Hood pitch: the servo position with the hood resting on its 0 deg stop and on its -55 deg stop
 *       (measured in the Shot Map Wizard). Linear in between.</li>
 *   <li>Compression gap: the servo position fully closed (pollen side, gap {@link #GAP_CLOSED_MM}) and fully
 *       open (gap {@link #GAP_OPEN_MM}). Gap mm is a nominal scale: the slider-crank is not linear, but the
 *       gap is only used as a per-ball constant and for tolerances, never for geometry.</li>
 * </ul>
 *
 * <p>Release geometry: ESTIMATES from the Nov 2026 CAD (muzzle about 2 in in front of the yaw pivot, 10.9 in
 * up). Launch angle is interpolated from {@link #LAUNCH_DEG_AT_ZERO} to {@link #LAUNCH_DEG_AT_MIN}. These only
 * shift the moving-shot lead by about the muzzle offset; measure them if moving shots miss sideways.
 */
public final class LauncherSetup {
    public static final double PITCH_MIN_DEG = -55.0, PITCH_MAX_DEG = 0.0;
    public static final double GAP_CLOSED_MM = 67.2, GAP_OPEN_MM = 95.7;
    public static final double RELEASE_FORWARD_IN = 2.0, RELEASE_LEFT_IN = 0.0, RELEASE_HEIGHT_IN = 10.9;
    public static final double LAUNCH_DEG_AT_ZERO = 60.0, LAUNCH_DEG_AT_MIN = 25.0;
    public static final double GEOMETRY_ERROR_IN = 1.0;

    public final double hoodAtZero, hoodAtMin, compressionClosed, compressionOpen;

    public LauncherSetup(double hoodAtZero, double hoodAtMin, double compressionClosed, double compressionOpen) {
        for (double v : new double[]{hoodAtZero, hoodAtMin, compressionClosed, compressionOpen})
            if (!(v >= 0 && v <= 1)) throw new IllegalArgumentException("Servo endpoints must be 0..1");
        if (Math.abs(hoodAtZero - hoodAtMin) < 0.05) throw new IllegalArgumentException("Hood endpoints are too close; re-measure the two hood stops");
        if (Math.abs(compressionClosed - compressionOpen) < 0.05) throw new IllegalArgumentException("Compression endpoints are too close; re-measure");
        this.hoodAtZero = hoodAtZero; this.hoodAtMin = hoodAtMin;
        this.compressionClosed = compressionClosed; this.compressionOpen = compressionOpen;
    }

    /** Placeholder until the wizard measures the stops: full servo range, so nothing moves past 0..1. */
    public static LauncherSetup unmeasured() { return new LauncherSetup(0.0, 1.0, 0.0, 1.0); }

    /** Pitch (radians) to hood servo position. */
    public CalibratedAxis pitchServo() {
        return new CalibratedAxis(new double[]{Math.toRadians(PITCH_MIN_DEG), Math.toRadians(PITCH_MAX_DEG)}, new double[]{hoodAtMin, hoodAtZero});
    }

    /** Hood servo position to pitch (radians): the "feedback" used when there is no feedback wire. */
    public CalibratedAxis pitchFromServo() {
        double a = Math.toRadians(PITCH_MIN_DEG), b = Math.toRadians(PITCH_MAX_DEG);
        return hoodAtMin < hoodAtZero ? new CalibratedAxis(new double[]{hoodAtMin, hoodAtZero}, new double[]{a, b})
                : new CalibratedAxis(new double[]{hoodAtZero, hoodAtMin}, new double[]{b, a});
    }

    /** Gap (mm) to compression servo position. */
    public CalibratedAxis gapServo() {
        return new CalibratedAxis(new double[]{GAP_CLOSED_MM, GAP_OPEN_MM}, new double[]{compressionClosed, compressionOpen});
    }

    public CalibratedAxis gapFromServo() {
        return compressionClosed < compressionOpen
                ? new CalibratedAxis(new double[]{compressionClosed, compressionOpen}, new double[]{GAP_CLOSED_MM, GAP_OPEN_MM})
                : new CalibratedAxis(new double[]{compressionOpen, compressionClosed}, new double[]{GAP_OPEN_MM, GAP_CLOSED_MM});
    }

    /** Gap (mm) for a compression servo position (the bench tuner works in servo positions). */
    public double gapMmForServo(double servo) { return gapFromServo().map(servo); }

    /** Pitch (degrees) for a hood servo position. */
    public double pitchDegForServo(double servo) { return Math.toDegrees(pitchFromServo().map(servo)); }

    /** Release geometry over the full hood and compression range (estimates, see class comment). */
    public LauncherGeometry geometry() {
        double[] pitches = {Math.toRadians(PITCH_MIN_DEG), Math.toRadians(PITCH_MAX_DEG)};
        double[] gaps = {GAP_CLOSED_MM, GAP_OPEN_MM};
        LauncherGeometry.Release[][] grid = new LauncherGeometry.Release[2][2];
        for (int i = 0; i < 2; i++) for (int j = 0; j < 2; j++) {
            double launch = Math.toRadians(i == 0 ? LAUNCH_DEG_AT_MIN : LAUNCH_DEG_AT_ZERO);
            grid[i][j] = new LauncherGeometry.Release(RELEASE_FORWARD_IN, RELEASE_LEFT_IN, RELEASE_HEIGHT_IN, launch);
        }
        return new LauncherGeometry(pitches, gaps, grid, pitchServo(), gapServo(), GEOMETRY_ERROR_IN);
    }

    /** Launch angle (radians) for a hood pitch, from the same estimate as {@link #geometry()}. */
    public static double launchRad(double pitchRad) {
        double u = (pitchRad - Math.toRadians(PITCH_MIN_DEG)) / Math.toRadians(PITCH_MAX_DEG - PITCH_MIN_DEG);
        u = Math.max(0, Math.min(1, u));
        return Math.toRadians(LAUNCH_DEG_AT_MIN + u * (LAUNCH_DEG_AT_ZERO - LAUNCH_DEG_AT_MIN));
    }

    public String toText() {
        return String.format(Locale.US, "hoodAtZero=%.5f%nhoodAtMin=%.5f%ncompressionClosed=%.5f%ncompressionOpen=%.5f%n",
                hoodAtZero, hoodAtMin, compressionClosed, compressionOpen);
    }

    public static LauncherSetup fromText(String text) {
        double hz = Double.NaN, hm = Double.NaN, cc = Double.NaN, co = Double.NaN;
        for (String line : text.split("\\r?\\n")) {
            String[] kv = line.trim().split("=", 2);
            if (kv.length != 2) continue;
            double v = Double.parseDouble(kv[1].trim());
            if (kv[0].equals("hoodAtZero")) hz = v;
            else if (kv[0].equals("hoodAtMin")) hm = v;
            else if (kv[0].equals("compressionClosed")) cc = v;
            else if (kv[0].equals("compressionOpen")) co = v;
        }
        return new LauncherSetup(hz, hm, cc, co);
    }
}
