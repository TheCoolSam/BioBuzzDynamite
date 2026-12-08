package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.config.ConfigStore;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Phase 3 R11: read-only pre-match verdict. Every item is OK, DEGRADED (match can run with less) or UNSAFE (do not
 * run like this), each with the exact fix. Pure logic: the OpMode only gathers the facts (no motion).
 */
public final class PreMatchCheck {
    public enum Level { OK, DEGRADED, UNSAFE }

    public static final class Item {
        public final String what, detail, fix;
        public final Level level;
        Item(String what, Level level, String detail, String fix) { this.what = what; this.level = level; this.detail = detail; this.fix = fix; }
        public String line() { return String.format(Locale.US, "%-8s %s: %s%s", level, what, detail, level == Level.OK || fix.isEmpty() ? "" : "  FIX: " + fix); }
    }

    /** Facts gathered by the OpMode. */
    public static final class Facts {
        public List<String> missingHardware = new ArrayList<String>();
        /** Ball path: architecture name, the feeder mapped, the architecture needs it. */
        public String architecture = "";
        public boolean feederNeeded, feederMapped;
        public boolean turretContinuous, turretUsable = true, turretNeedsCentre, turretFaulted;
        public String turretProblem = "", turretTravel = "";
        public boolean cameraConnected, cameraRunning;
        public int pipeline = -1, expectedPipeline = 0;
        public boolean visionCalibrated;
        public List<String> visionProblems = new ArrayList<String>();
        public boolean allianceSet;
        public boolean odometryUsable, odometryChecked;
        public double batteryVolts = Double.NaN;
        public List<ConfigStore.Entry> configs = new ArrayList<ConfigStore.Entry>();
        public List<ConfigStore.Status> configStatus = new ArrayList<ConfigStore.Status>();
        public boolean competitionLocked;
        public int pollenShots, nectarShots;
        public boolean hoodCalibrated, compressionVerified;
        public List<String> autos = new ArrayList<String>();
    }

    public static final class Report {
        public final List<Item> items = new ArrayList<Item>();
        public Level overall = Level.OK;
        public String headline() {
            int u = 0, d = 0;
            for (Item i : items) { if (i.level == Level.UNSAFE) u++; else if (i.level == Level.DEGRADED) d++; }
            return overall + (u + d == 0 ? ": all checks OK" : String.format(Locale.US, ": %d unsafe, %d degraded", u, d));
        }
    }

    public static Report run(Facts f) {
        Report r = new Report();
        add(r, "Hardware", f.missingHardware.isEmpty() ? Level.OK : Level.UNSAFE, f.missingHardware.isEmpty() ? "all mapped" : "missing " + f.missingHardware,
                "check the configuration names / wiring (Setup 1)");
        if (f.feederNeeded && !f.feederMapped) add(r, "Ball path", Level.UNSAFE, f.architecture + " needs the feeder motor, not mapped", "map it, or switch the architecture in Setup 7 (Create+Triangle)");
        else add(r, "Ball path", f.architecture.isEmpty() ? Level.DEGRADED : Level.OK, f.architecture.isEmpty() ? "no Setup 7 profile" : f.architecture, "run Setup 7");
        if (f.turretContinuous) {
            if (!f.turretUsable) add(r, "Turret", Level.UNSAFE, f.turretProblem, "Setup 4b");
            else if (f.turretFaulted) add(r, "Turret", Level.UNSAFE, "faulted: " + f.turretProblem, "check feedback wiring; restart");
            else if (f.turretNeedsCentre) add(r, "Turret", Level.UNSAFE, "centre not confirmed", "turret on its mark, confirm in INIT");
            else add(r, "Turret", Level.OK, f.turretTravel, "");
        } else add(r, "Turret", Level.DEGRADED, "positional servo (about +-70 deg)" + (f.turretTravel.isEmpty() ? "" : ": " + f.turretTravel), "CR turret + feedback for +-120 (Setup 4b)");
        if (!f.cameraConnected) add(r, "Camera", Level.DEGRADED, "Limelight not found", "check USB / Ethernet; manual aim only");
        else if (f.pipeline >= 0 && f.pipeline != f.expectedPipeline) add(r, "Camera", Level.UNSAFE, "pipeline " + f.pipeline + ", expected " + f.expectedPipeline, "switch the Limelight pipeline");
        else add(r, "Camera", Level.OK, f.cameraRunning ? "running" : "connected", "");
        add(r, "Vision calibration", f.visionCalibrated ? Level.OK : Level.DEGRADED, f.visionCalibrated ? "complete" : f.visionProblems.toString(), "Setup 6 (no automatic shots until done)");
        add(r, "Alliance", f.allianceSet ? Level.OK : Level.UNSAFE, f.allianceSet ? "set" : "NOT SET (targets nothing in competition)", "pick it in the auto INIT or Match");
        if (!f.odometryChecked) add(r, "Odometry", Level.DEGRADED, "pods not checked", "BIOBUZZ Tuning pod check (no moving shots / memory)");
        else add(r, "Odometry", f.odometryUsable ? Level.OK : Level.UNSAFE, f.odometryUsable ? "Pinpoint OK" : "Pinpoint not reading", "check the Pinpoint I2C cable");
        if (!Double.isFinite(f.batteryVolts)) add(r, "Battery", Level.DEGRADED, "no reading", "");
        else add(r, "Battery", f.batteryVolts >= 12.8 ? Level.OK : f.batteryVolts >= 12.3 ? Level.DEGRADED : Level.UNSAFE,
                String.format(Locale.US, "%.2f V", f.batteryVolts), "fresh battery (12.8 V or more resting)");
        for (int i = 0; i < f.configs.size(); i++) {
            ConfigStore.Entry e = f.configs.get(i);
            ConfigStore.Status s = f.configStatus.get(i);
            if (s == ConfigStore.Status.OK) continue;
            Level l = s == ConfigStore.Status.CORRUPT ? Level.UNSAFE : s == ConfigStore.Status.STALE ? (e.required ? Level.UNSAFE : Level.DEGRADED)
                    : s == ConfigStore.Status.MISSING ? (e.required ? Level.UNSAFE : Level.OK) : Level.DEGRADED;
            if (l == Level.OK) continue;
            add(r, "Config " + e.file, l, s.name().toLowerCase(Locale.US) + " (" + e.what + ")", s == ConfigStore.Status.UNTRACKED ? "re-save in " + e.madeBy : "redo " + e.madeBy + " or roll back in Dynamite AutoTune");
        }
        add(r, "Competition lock", f.competitionLocked ? Level.OK : Level.DEGRADED, f.competitionLocked ? "on" : "off", "turn it on in Dynamite AutoTune once tuned");
        add(r, "Shooting envelope", f.pollenShots + f.nectarShots > 0 ? Level.OK : Level.DEGRADED,
                String.format(Locale.US, "pollen %d / nectar %d shot points", f.pollenShots, f.nectarShots), "Setup 3 Shot Map Wizard");
        add(r, "Hood / compression", f.hoodCalibrated && f.compressionVerified ? Level.OK : Level.DEGRADED,
                (f.hoodCalibrated ? "hood ok" : "hood NOT calibrated") + ", " + (f.compressionVerified ? "compression ok" : "compression NOT verified"), "Setup 5 / Setup 3 step 1 (automatic shots blocked)");
        add(r, "Autos", f.autos.isEmpty() ? Level.DEGRADED : Level.OK, f.autos.isEmpty() ? "none usable" : f.autos.toString(), "");
        return r;
    }

    private static void add(Report r, String what, Level l, String detail, String fix) {
        r.items.add(new Item(what, l, detail, fix));
        if (l.ordinal() > r.overall.ordinal()) r.overall = l;
    }

    private PreMatchCheck() { }
}
