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
    public final Profile intake = new Profile("intake", "intake"), transfer = new Profile("transfer", "transfer"), feeder = new Profile("feeder", "feeder");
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

    public String toText() {
        StringBuilder b = new StringBuilder("# Intake / transfer / feeder (Setup 7)\nrevision=" + revision + "\nautoSpinWhenStaged=" + autoSpinWhenStaged + "\n");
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
