package org.firstinspires.ftc.teamcode.scoring;

import java.util.Locale;

/**
 * Counts balls coming INTO the robot from the speed dip of the intake (or transfer) motor: when a ball is grabbed the
 * roller slows for a moment, then recovers. Pure logic: commanded power and measured speed in, "one ball" out.
 *
 * <ul>
 *   <li>Only while the motor is pulling inward at {@link Config#minPower} or more, after {@link Config#spinUpSec} at a
 *       steady power (a power change re-learns the free speed).</li>
 *   <li>The free speed (baseline) is learned while no dip is in progress.</li>
 *   <li>A dip starts when the speed falls {@link Config#dipFraction} below the baseline and ends when it is back within
 *       {@link Config#recoverFraction}. One ball = one dip lasting {@link Config#minDipSec}..{@link Config#maxDipSec}.
 *       Longer = a stall or jam (not counted); shorter = noise (not counted). A second dip within
 *       {@link Config#minGapSec} of a counted ball is not counted.</li>
 * </ul>
 * OFF by default. The count limit and the colour-sensor cross-check live in the caller ({@link BallInventory},
 * {@link IntakeCountCheck}).
 */
public final class IntakeDipCounter {
    public enum Motor { INTAKE, TRANSFER }

    public static final String FILE = "biobuzz_ball_counter.txt";

    public static final class Config {
        public boolean enabled = false;
        /** Set true by the tuning screen once ball dips were clearly bigger than the empty-run noise. */
        public boolean tuned = false;
        public Motor motor = Motor.INTAKE;
        public double minPower = 0.1, spinUpSec = 0.35, baselineTauSec = 0.3;
        public double dipFraction = 0.15, recoverFraction = 0.07;
        public double minDipSec = 0.03, maxDipSec = 0.6, minGapSec = 0.2;

        public Config copy() { return fromText(toText()); }

        public String problems() {
            if (!(minPower > 0 && minPower <= 1)) return "minPower must be 0..1";
            if (!(dipFraction > 0.02 && dipFraction < 0.9)) return "dip threshold must be 2..90 %";
            if (!(recoverFraction >= 0 && recoverFraction < dipFraction)) return "recover must be under the dip threshold";
            if (!(minDipSec >= 0 && maxDipSec > minDipSec)) return "dip time window is empty";
            if (!(spinUpSec >= 0 && baselineTauSec > 0 && minGapSec >= 0)) return "timing must be positive";
            return "";
        }

        public String toText() {
            return String.format(Locale.US, "counter.enabled=%b\ncounter.tuned=%b\ncounter.motor=%s\ncounter.minPower=%s\ncounter.spinUpSec=%s\n"
                            + "counter.baselineTauSec=%s\ncounter.dipFraction=%s\ncounter.recoverFraction=%s\ncounter.minDipSec=%s\n"
                            + "counter.maxDipSec=%s\ncounter.minGapSec=%s\n",
                    enabled, tuned, motor, minPower, spinUpSec, baselineTauSec, dipFraction, recoverFraction, minDipSec, maxDipSec, minGapSec);
        }

        public static Config fromText(String text) {
            Config c = new Config();
            if (text == null) return c;
            for (String line : text.split("\n")) {
                int eq = line.indexOf('=');
                if (eq < 0) continue;
                String k = line.substring(0, eq).trim(), v = line.substring(eq + 1).trim();
                try {
                    switch (k) {
                        case "counter.enabled": c.enabled = Boolean.parseBoolean(v); break;
                        case "counter.tuned": c.tuned = Boolean.parseBoolean(v); break;
                        case "counter.motor": c.motor = Motor.valueOf(v); break;
                        case "counter.minPower": c.minPower = Double.parseDouble(v); break;
                        case "counter.spinUpSec": c.spinUpSec = Double.parseDouble(v); break;
                        case "counter.baselineTauSec": c.baselineTauSec = Double.parseDouble(v); break;
                        case "counter.dipFraction": c.dipFraction = Double.parseDouble(v); break;
                        case "counter.recoverFraction": c.recoverFraction = Double.parseDouble(v); break;
                        case "counter.minDipSec": c.minDipSec = Double.parseDouble(v); break;
                        case "counter.maxDipSec": c.maxDipSec = Double.parseDouble(v); break;
                        case "counter.minGapSec": c.minGapSec = Double.parseDouble(v); break;
                        default: break;
                    }
                } catch (RuntimeException ignored) { /* keep the default for a bad value */ }
            }
            return c;
        }
    }

    /** One finished dip (counted or not), for the tuning screen and telemetry. */
    public static final class Dip {
        public final double depth, seconds, atSec;
        public final boolean counted, jam;
        Dip(double depth, double seconds, double atSec, boolean counted, boolean jam) {
            this.depth = depth; this.seconds = seconds; this.atSec = atSec; this.counted = counted; this.jam = jam;
        }
    }

    private final Config c;
    private double lastPower = Double.NaN, steadySince = Double.NaN, baseline = Double.NaN, lastNow = Double.NaN;
    private boolean inDip, jamFlagged;
    private double dipStart = Double.NaN, dipDepth, lastCountAt = Double.NEGATIVE_INFINITY;
    private double maxQuietDrop;
    private int counted, jams, rejected;
    private Dip lastDip;
    private boolean jamNow;

    public IntakeDipCounter(Config c) { this.c = c; }

    public Config config() { return c; }

    /**
     * One loop.
     * @param power commanded inward power, -1..1 (+ = pulling balls in), before the motor's own direction setting
     * @param speed measured speed magnitude (any unit, e.g. ticks/s); NaN if not available
     * @param suppress true while dips are not balls coming in (feeding a shot through the counted motor, ejecting)
     * @return true if a ball was counted this loop
     */
    public boolean update(double now, double power, double speed, boolean suppress) {
        double dt = Double.isFinite(lastNow) ? Math.max(0, now - lastNow) : 0;
        lastNow = now;
        jamNow = false;
        if (!Double.isFinite(speed) || !Double.isFinite(power) || power < c.minPower || suppress) { idle(); return false; }
        speed = Math.abs(speed);
        if (!Double.isFinite(lastPower) || Math.abs(power - lastPower) > 0.05 || !Double.isFinite(steadySince)) {
            lastPower = power; steadySince = now; baseline = Double.NaN; inDip = false; jamFlagged = false;
        }
        if (now - steadySince < c.spinUpSec) { baseline = speed; return false; }
        if (!Double.isFinite(baseline) || baseline <= 1e-6) { baseline = speed; return false; }
        double drop = 1 - speed / baseline;
        if (!inDip) {
            if (drop >= c.dipFraction) { inDip = true; dipStart = now; dipDepth = drop; jamFlagged = false; return false; }
            maxQuietDrop = Math.max(maxQuietDrop, drop);
            baseline += Math.min(1, dt / c.baselineTauSec) * (speed - baseline);
            return false;
        }
        dipDepth = Math.max(dipDepth, drop);
        double dur = now - dipStart;
        if (dur > c.maxDipSec && !jamFlagged) { jamFlagged = true; jams++; jamNow = true; }
        if (drop > c.recoverFraction) return false;
        // Recovered: judge the dip.
        inDip = false;
        boolean jam = dur > c.maxDipSec;
        boolean ok = !jam && dur >= c.minDipSec && now - lastCountAt >= c.minGapSec;
        if (ok) { counted++; lastCountAt = now; } else if (!jam) rejected++;
        lastDip = new Dip(dipDepth, dur, now, ok, jam);
        return ok;
    }

    private void idle() {
        lastPower = Double.NaN; steadySince = Double.NaN; baseline = Double.NaN; inDip = false; jamFlagged = false;
    }

    /** Forget the empty-run noise record (tuning screen). */
    public void resetNoise() { maxQuietDrop = 0; }

    /** Largest drop below the baseline seen while no dip was in progress (empty-run noise). */
    public double maxQuietDrop() { return maxQuietDrop; }

    public boolean dipInProgress() { return inDip; }

    /** True in the loop a dip passed {@link Config#maxDipSec} (a stall or jam, not a ball). */
    public boolean jamNow() { return jamNow; }

    public Dip lastDip() { return lastDip; }

    public int counted() { return counted; }

    public int jams() { return jams; }

    public int rejected() { return rejected; }

    public double baseline() { return baseline; }

    public String describe() {
        return String.format(Locale.US, "%s dip count: %d in, %d ignored, %d stalls%s", c.motor.name().toLowerCase(Locale.US), counted, rejected, jams,
                lastDip == null ? "" : String.format(Locale.US, " | last dip %.0f %% for %.2f s", lastDip.depth * 100, lastDip.seconds));
    }
}
