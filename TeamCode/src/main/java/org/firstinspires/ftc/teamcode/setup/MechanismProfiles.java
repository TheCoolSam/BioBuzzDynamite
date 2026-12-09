package org.firstinspires.ftc.teamcode.setup;

import java.io.IOException;
import java.io.StringReader;
import java.util.Locale;
import java.util.Properties;

/**
 * Intake, transfer and feeder tuning, separate from the code so a motor swap (1150 rpm intake, 435 rpm transfer, a
 * new feeder gearbox) is a re-tune in Setup 7, not a code change. Saved on the Control Hub with a revision.
 * Without the file, intake/transfer use the old saved powers and directions (exactly as at the Dec 5 event) and the
 * feeder is reported as not set up.
 */
public final class MechanismProfiles {
    public static final int REVISION = 1;
    public static final String FILE = "biobuzz_mechanisms.txt";

    public static final class Profile {
        public final String name;
        public String deviceName;
        public double power = 1, slewPerSec = 0;   // 0 = no acceleration limit
        public boolean reversed;
        /** Free speed of the motor as installed, for the record (312, 435, 1150...). */
        public double motorRpm = Double.NaN;
        /** Stall current, amps (Setup 7); NaN = current jam check off. */
        public double stallAmps = Double.NaN;
        public boolean tuned;
        private double applied;

        Profile(String name, String deviceName) { this.name = name; this.deviceName = deviceName; }

        /** Power to send for a wanted -1..1 command, with the profile's power, direction and slew. */
        public double output(double want, double dt) {
            double target = Math.max(-1, Math.min(1, want)) * power;
            if (slewPerSec > 0 && target != 0) {
                double step = slewPerSec * Math.max(0, dt);
                applied += Math.max(-step, Math.min(step, target - applied));
            } else applied = target;   // stopping is always immediate
            return (reversed ? -1 : 1) * applied;
        }

        public String describe() {
            return String.format(Locale.US, "%s '%s': power %.2f%s%s%s%s", name, deviceName, power, reversed ? " reversed" : "",
                    Double.isFinite(motorRpm) ? String.format(Locale.US, ", %.0f rpm motor", motorRpm) : "",
                    Double.isFinite(stallAmps) ? String.format(Locale.US, ", stall %.1f A", stallAmps) : "", tuned ? "" : " (NOT TUNED)");
        }
    }

    public int revision = REVISION;
    /**
     * Which ball path is built (R03): INTEGRATED_TRANSFER (the transfer stages and releases, as at the Dec 5 event and
     * with the new big goBILDA wheels) or DEDICATED_FEEDER (optional DC feeder). Chosen in Setup 7 and NEVER switched
     * by the code: a configured feeder that is missing is a ball-path fault.
     */
    public org.firstinspires.ftc.teamcode.scoring.ScoringSequencer.Architecture architecture =
            org.firstinspires.ftc.teamcode.scoring.ScoringSequencer.Architecture.INTEGRATED_TRANSFER;
    /** Measured in Setup 7: release mechanism keeps running this long after the stage clears; NaN = not measured. */
    public double feedAfterClearSec = Double.NaN;
    /** Measured in Setup 7: stage-to-release delay (feed start to ball leaving the stage), s; NaN = not measured. */
    public double stageToReleaseSec = Double.NaN;
    /** Pre-spin isolation back-off of the transfer, s (0 = none). Validated on the robot in Setup 7? */
    public double isolationBackoffSec = 0.15;
    public boolean isolationValidated;
    /** Balls the robot can hold (for the inventory); -1 = not set. */
    public int capacity = -1;
    public final Profile intake = new Profile("intake", "intake"), transfer = new Profile("transfer", "transfer"), feeder = new Profile("feeder", "feeder");
    /**
     * Burst cadence (Worlds W04): rpm band for a same-type follow-up ball right after a release (for example 0.08 =
     * within 8 %). NaN = OFF (default). Set in Setup 7 with Create + L1, only after Setup 8 trials at that band score.
     */
    public double burstRpmTolerance = Double.NaN;
    /** Spin the flywheel automatically once a ball is staged (one-driver mode). */
    public boolean autoSpinWhenStaged = true;

    public static MechanismProfiles load(MatchSettings legacy) {
        MechanismProfiles m = fromText(BringUpStorage.read(FILE));
        if (m.revision == REVISION && m.intake.tuned) return m;
        // Old robot setup: powers from BIOBUZZ Tuning, directions from Simple Auto.
        m.intake.power = legacy.intakePower; m.intake.reversed = DriveDirections.intakeReversed();
        m.transfer.power = legacy.transferPower; m.transfer.reversed = DriveDirections.transferReversed(); m.transfer.stallAmps = legacy.transferStallAmps;
        return m;
    }

    public boolean save() { return BringUpStorage.write(FILE, toText()); }

    /** Sequencer settings that come from Setup 7 (measured values only; defaults otherwise). */
    public void applyTo(org.firstinspires.ftc.teamcode.scoring.ScoringSequencer.Config c) {
        if (feedAfterClearSec > 0 && feedAfterClearSec < 1) c.feedAfterClearSec = feedAfterClearSec;
        if (stageToReleaseSec > 0 && stageToReleaseSec < 2) c.feedTimeoutSec = Math.max(0.4, Math.min(2, 3 * stageToReleaseSec));
        c.legacyBackoffSec = isolationBackoffSec;
        c.burstRpmTolerance = burstValid(burstRpmTolerance) ? burstRpmTolerance : Double.NaN;
    }

    /** A burst band is only used between 5 % and 15 %; anything else is OFF. */
    public static boolean burstValid(double v) { return Double.isFinite(v) && v >= 0.05 && v <= 0.15; }

    /** Setup 7 Create + L1: OFF -> 6 % -> 8 % -> 10 % -> OFF. */
    public void cycleBurst() {
        burstRpmTolerance = !burstValid(burstRpmTolerance) ? 0.06 : burstRpmTolerance < 0.07 ? 0.08 : burstRpmTolerance < 0.09 ? 0.10 : Double.NaN;
    }

    public String describeBurst() {
        return burstValid(burstRpmTolerance) ? String.format(java.util.Locale.US, "ON: next same-type ball feeds within %.0f %% of the speed", 100 * burstRpmTolerance)
                : "OFF (one ball, wheel fully back to speed)";
    }

    public String describeArchitecture(boolean feederMapped) {
        boolean dedicated = architecture == org.firstinspires.ftc.teamcode.scoring.ScoringSequencer.Architecture.DEDICATED_FEEDER;
        if (dedicated && !feederMapped) return "DEDICATED FEEDER configured but '" + feeder.deviceName + "' MISSING: BALL PATH FAULT (no silent switch)";
        return (dedicated ? "DEDICATED FEEDER" : "INTEGRATED TRANSFER (transfer stages and releases)")
                + (Double.isFinite(feedAfterClearSec) ? "" : " | release timing NOT measured (Setup 7)")
                + (isolationValidated ? "" : String.format(java.util.Locale.US, " | preload back-off %.2f s NOT validated", isolationBackoffSec));
    }

    public String toText() {
        StringBuilder b = new StringBuilder("# Intake / transfer / feeder (Setup 7)\nrevision=" + revision + "\nautoSpinWhenStaged=" + autoSpinWhenStaged + "\n");
        b.append("architecture=").append(architecture.name()).append("\nfeedAfterClearSec=").append(feedAfterClearSec).append("\nstageToReleaseSec=").append(stageToReleaseSec)
                .append("\nisolationBackoffSec=").append(isolationBackoffSec).append("\nisolationValidated=").append(isolationValidated).append("\ncapacity=").append(capacity)
                .append("\nburstRpmTolerance=").append(burstRpmTolerance).append('\n');
        for (Profile p : new Profile[]{intake, transfer, feeder}) {
            b.append(p.name).append(".device=").append(p.deviceName).append('\n').append(p.name).append(".power=").append(p.power).append('\n')
                    .append(p.name).append(".reversed=").append(p.reversed).append('\n').append(p.name).append(".slew=").append(p.slewPerSec).append('\n')
                    .append(p.name).append(".motorRpm=").append(p.motorRpm).append('\n').append(p.name).append(".stallAmps=").append(p.stallAmps).append('\n')
                    .append(p.name).append(".tuned=").append(p.tuned).append('\n');
        }
        return b.toString();
    }

    public static MechanismProfiles fromText(String text) {
        MechanismProfiles m = new MechanismProfiles();
        if (text == null) { m.revision = 0; return m; }
        Properties p = new Properties();
        try { p.load(new StringReader(text)); } catch (IOException | IllegalArgumentException e) { m.revision = 0; return m; }
        m.revision = (int) num(p, "revision", 0);
        m.autoSpinWhenStaged = !"false".equalsIgnoreCase(p.getProperty("autoSpinWhenStaged", "true").trim());
        try { m.architecture = org.firstinspires.ftc.teamcode.scoring.ScoringSequencer.Architecture.valueOf(p.getProperty("architecture", "INTEGRATED_TRANSFER").trim()); }
        catch (IllegalArgumentException e) { m.revision = 0; }
        m.feedAfterClearSec = num(p, "feedAfterClearSec", Double.NaN);
        m.stageToReleaseSec = num(p, "stageToReleaseSec", Double.NaN);
        m.isolationBackoffSec = Math.max(0, Math.min(0.5, num(p, "isolationBackoffSec", 0.15)));
        m.isolationValidated = Boolean.parseBoolean(p.getProperty("isolationValidated", "false").trim());
        m.capacity = (int) num(p, "capacity", -1);
        m.burstRpmTolerance = num(p, "burstRpmTolerance", Double.NaN);
        if (!burstValid(m.burstRpmTolerance)) m.burstRpmTolerance = Double.NaN;
        for (Profile f : new Profile[]{m.intake, m.transfer, m.feeder}) {
            f.deviceName = p.getProperty(f.name + ".device", f.deviceName).trim();
            f.power = Math.max(0, Math.min(1, num(p, f.name + ".power", 1)));
            f.reversed = Boolean.parseBoolean(p.getProperty(f.name + ".reversed", "false").trim());
            f.slewPerSec = Math.max(0, num(p, f.name + ".slew", 0));
            f.motorRpm = num(p, f.name + ".motorRpm", Double.NaN);
            f.stallAmps = num(p, f.name + ".stallAmps", Double.NaN);
            f.tuned = Boolean.parseBoolean(p.getProperty(f.name + ".tuned", "false").trim());
        }
        return m;
    }

    private static double num(Properties p, String key, double fallback) {
        try { double v = Double.parseDouble(p.getProperty(key, "").trim()); return Double.isNaN(v) ? fallback : v; }
        catch (NumberFormatException e) { return fallback; }
    }
}
