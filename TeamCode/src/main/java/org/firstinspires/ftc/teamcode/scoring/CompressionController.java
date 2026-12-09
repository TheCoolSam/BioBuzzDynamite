package org.firstinspires.ftc.teamcode.scoring;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;

import java.io.IOException;
import java.io.StringReader;
import java.util.Locale;
import java.util.Properties;

/**
 * Pollen / nectar compression. Pure logic.
 *
 * <p>Pollen only gets past the compression plate at the NECTAR (open) setting and is shot at the POLLEN (squeezed)
 * setting, so for pollen the controller has two steps: LOAD (open) and SHOOT (squeezed). Nectar uses the nectar
 * setting for both.
 *
 * <p><b>Readiness is ESTIMATED.</b> The compression servo has no position feedback, so "ready" means "enough time has
 * passed for a move this size" ({@link Calibration#settleSec(double)}), measured in the Compression Calibration
 * OpMode. Telemetry says ESTIMATED; it never claims the gap was reached.
 *
 * <p>Between the two settings the plate passes only through gaps between them, which are both safe, and every
 * command is clamped to the measured safe range.
 */
public final class CompressionController {
    public enum Step { LOAD, SHOOT }

    /** Measured settings, saved with a revision number. */
    public static final class Calibration {
        public static final int REVISION = 1;
        public int revision = REVISION;
        public double pollenPosition = Double.NaN, nectarPosition = Double.NaN;
        /** Optional separate LOADING position (plate open while a ball travels); NaN = use the nectar position. */
        public double loadPosition = Double.NaN;
        /** Gap measured at each setting, mm (with calipers or a gauge), for the record and the screen. */
        public double pollenGapMm = Double.NaN, nectarGapMm = Double.NaN;
        /** Servo positions the plate may use without hitting anything. */
        public double safeMin = Double.NaN, safeMax = Double.NaN;
        /** Measured: seconds for the plate to cross the whole pollen-to-nectar move, and a fixed extra. */
        public double fullMoveSec = Double.NaN, extraSec = 0.05;
        public boolean verified;

        public String problems() {
            if (revision != REVISION) return "old revision: calibrate again";
            if (!(safeMin >= 0 && safeMax <= 1 && safeMin < safeMax)) return "safe range not set";
            if (!(pollenPosition >= safeMin && pollenPosition <= safeMax)) return "pollen setting not set or outside the safe range";
            if (!(nectarPosition >= safeMin && nectarPosition <= safeMax)) return "nectar setting not set or outside the safe range";
            if (!(fullMoveSec > 0 && fullMoveSec < 3)) return "settling time not measured";
            if (Double.isFinite(loadPosition) && !(loadPosition >= safeMin && loadPosition <= safeMax)) return "load setting outside the safe range";
            return "";
        }

        public boolean usable() { return problems().isEmpty(); }

        /** Seconds to allow for a move of this many servo units. */
        public double settleSec(double move) {
            double span = Math.abs(pollenPosition - nectarPosition);
            return extraSec + fullMoveSec * (span > 1e-6 ? Math.min(2, Math.abs(move) / span) : 1);
        }

        public String toText() {
            return "# Compression calibration\nrevision=" + revision + "\npollenPosition=" + pollenPosition + "\nnectarPosition=" + nectarPosition
                    + "\npollenGapMm=" + pollenGapMm + "\nnectarGapMm=" + nectarGapMm + "\nsafeMin=" + safeMin + "\nsafeMax=" + safeMax
                    + "\nfullMoveSec=" + fullMoveSec + "\nextraSec=" + extraSec + "\nverified=" + verified + "\nloadPosition=" + loadPosition + "\n";
        }

        public static Calibration fromText(String text) {
            Calibration c = new Calibration();
            c.revision = 0;
            if (text == null) return c;
            Properties p = new Properties();
            try { p.load(new StringReader(text)); } catch (IOException | IllegalArgumentException e) { return c; }
            c.revision = (int) num(p, "revision", 0);
            c.pollenPosition = num(p, "pollenPosition", Double.NaN);
            c.nectarPosition = num(p, "nectarPosition", Double.NaN);
            c.pollenGapMm = num(p, "pollenGapMm", Double.NaN);
            c.nectarGapMm = num(p, "nectarGapMm", Double.NaN);
            c.safeMin = num(p, "safeMin", Double.NaN);
            c.safeMax = num(p, "safeMax", Double.NaN);
            c.fullMoveSec = num(p, "fullMoveSec", Double.NaN);
            c.extraSec = num(p, "extraSec", 0.05);
            c.verified = Boolean.parseBoolean(p.getProperty("verified"));
            c.loadPosition = num(p, "loadPosition", Double.NaN);
            return c;
        }
    }

    private final Calibration cal;
    private double commanded = Double.NaN, readyAt = Double.POSITIVE_INFINITY;
    private BallType ball;
    private Step step;

    public CompressionController(Calibration cal) { this.cal = cal; }

    public boolean calibrated() { return cal != null && cal.usable(); }

    /** Asks for the setting for this ball and step. Returns the servo position to send (NaN = uncalibrated: send nothing). */
    public double select(BallType type, Step s, double nowSec) {
        ball = type;
        step = s;
        if (!calibrated()) return Double.NaN;
        double want = type == BallType.POLLEN && s == Step.SHOOT ? cal.pollenPosition
                : type == BallType.NECTAR && s == Step.SHOOT ? cal.nectarPosition
                : Double.isFinite(cal.loadPosition) ? cal.loadPosition : cal.nectarPosition;
        want = Math.max(cal.safeMin, Math.min(cal.safeMax, want));
        if (Double.isNaN(commanded)) { readyAt = nowSec + cal.settleSec(cal.safeMax - cal.safeMin); commanded = want; }   // unknown start: allow a full move
        else if (want != commanded) {
            // Also right when a move is reversed halfway: the plate is never further away than the old target.
            readyAt = nowSec + cal.settleSec(want - commanded);
            commanded = want;
        }
        return commanded;
    }

    /** True once the plate has had time to arrive (estimated, not measured). */
    public boolean ready(double nowSec) { return calibrated() && nowSec >= readyAt; }

    public double commanded() { return commanded; }

    /** The ball type the current command was chosen for (null = not driven). Lets the sequencer check plan coherence. */
    public BallType setFor() { return calibrated() && Double.isFinite(commanded) ? ball : null; }

    public String describe(double nowSec) {
        if (!calibrated()) return "NOT CALIBRATED (" + (cal == null ? "no file" : cal.problems()) + "): compression not driven";
        double gap = ball == BallType.POLLEN && step == Step.SHOOT ? cal.pollenGapMm : cal.nectarGapMm;
        return String.format(Locale.US, "%s %s -> %.3f%s | %s (ESTIMATED)", ball, step, commanded,
                Double.isFinite(gap) ? String.format(Locale.US, " (gap %.1f mm measured)", gap) : "",
                ready(nowSec) ? "READY" : String.format(Locale.US, "moving, %.2f s", readyAt - nowSec));
    }

    private static double num(Properties p, String key, double fallback) {
        try {
            double v = Double.parseDouble(p.getProperty(key, ""));
            return Double.isFinite(v) ? v : fallback;
        } catch (NumberFormatException e) { return fallback; }
    }
}
