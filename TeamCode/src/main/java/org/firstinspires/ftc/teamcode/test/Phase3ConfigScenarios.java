package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.config.ConfigStore;
import org.firstinspires.ftc.teamcode.config.ProfileComparison;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/** Phase 3 R09: versioned config store and profile comparison. */
public final class Phase3ConfigScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    static final class MemIo implements ConfigStore.Io {
        final Map<String, String> files = new HashMap<String, String>();
        boolean failRename, corruptTmp, failWrites;
        public String read(String n) { return files.get(n); }
        public boolean write(String n, String t) { if (failWrites) return false; files.put(n, corruptTmp && n.endsWith(".tmp") ? t + "x" : t); return true; }
        public boolean rename(String a, String b) { if (failRename || !files.containsKey(a)) return false; files.put(b, files.remove(a)); return true; }
        public boolean delete(String n) { files.remove(n); return true; }
    }

    public static void main(String[] args) {
        store();
        comparison();
        System.out.println("PHASE 3 CONFIG CHECKS PASSED (" + passed + ")");
    }

    static void store() {
        MemIo io = new MemIo();
        ConfigStore s = new ConfigStore(io);
        String turret = "biobuzz_turret_setup.txt", cam = "biobuzz_hive_calibration.txt", mech = "biobuzz_mechanisms.txt";
        check(s.status(turret) == ConfigStore.Status.MISSING, "Store: missing file reported");
        io.files.put(mech, "old=1\n");
        check(s.status(mech) == ConfigStore.Status.UNTRACKED, "Store: a pre-Phase-3 file is UNTRACKED (not silently OK)");
        check(s.save(turret, "a=1\n", 1000, "first"), "Store: save");
        check(s.status(turret) == ConfigStore.Status.OK && s.manifest().get(turret).version == 1, "Store: versioned + OK");
        check(!io.files.containsKey(turret + ".tmp"), "Store: no temp file left behind");
        check(s.save(turret, "a=2\n", 2000, ""), "Store: second save");
        check("a=1\n".equals(io.files.get(turret + ".lkg")) && s.manifest().get(turret).version == 2, "Store: last known good kept, version 2");
        check(s.rollback(turret, 3000) && "a=1\n".equals(io.files.get(turret)), "Store: rollback restores the last known good");
        check("a=2\n".equals(io.files.get(turret + ".lkg")), "Store: rollback is itself undoable");
        // Read-back mismatch: target untouched.
        io.corruptTmp = true;
        check(!s.save(turret, "a=9\n", 4000, "") && "a=1\n".equals(io.files.get(turret)) && s.lastError().contains("read-back"), "Store: failed read-back leaves the old file");
        io.corruptTmp = false;
        // Rename refused: verified direct write fallback.
        io.failRename = true;
        check(s.save(turret, "a=3\n", 5000, "") && "a=3\n".equals(io.files.get(turret)), "Store: rename-over refused -> verified direct write");
        io.failRename = false;
        // Edited outside the tools.
        io.files.put(turret, "a=hacked\n");
        check(s.status(turret) == ConfigStore.Status.CORRUPT, "Store: CRC mismatch = CORRUPT");
        check(s.save(turret, "a=4\n", 6000, ""), "Store: re-save");
        check(s.save(cam, "cam=1\n", 6000, "") && s.save(mech, "m=1\n", 6000, ""), "Store: other files saved");
        // Hardware change invalidates only what depends on it.
        check(s.bumpHardware(ConfigStore.Hardware.CAMERA), "Store: bump camera");
        check(s.status(cam) == ConfigStore.Status.STALE, "Store: camera change -> vision calibration STALE");
        check(s.status(turret) == ConfigStore.Status.OK && s.status(mech) == ConfigStore.Status.OK, "Store: camera change leaves turret + mechanisms OK");
        s.bumpHardware(ConfigStore.Hardware.TURRET);
        check(s.status(turret) == ConfigStore.Status.STALE && s.status(cam) == ConfigStore.Status.STALE, "Store: turret change -> turret setup AND vision (pivot) STALE");
        check(s.save(cam, "cam=2\n", 7000, "") && s.status(cam) == ConfigStore.Status.OK, "Store: redoing the calibration records the new revisions");
        // Competition lock.
        s.setLocked(true, 8000);
        check(!s.save(turret, "a=5\n", 8000, "") && s.lastError().contains("LOCK") && "a=4\n".equals(io.files.get(turret)), "Store: competition lock refuses config writes");
        check(s.save("biobuzz_shotlog_123.csv", "x", 8000, ""), "Store: logs still save while locked");
        check(!s.rollback(turret, 8000), "Store: rollback refused while locked");
        s.setLocked(false, 9000);
        // Backup / restore round trip, with damage detection.
        String b = s.backup();
        io.files.put(turret, "a=broken\n");
        check(s.restore(b, 10000) && "a=4\n".equals(io.files.get(turret)) && "cam=2\n".equals(io.files.get(cam)), "Store: backup restores every file");
        String damaged = b.replace("cam=2", "cam=7");
        io.files.put(cam, "cam=keep\n");
        check(!s.restore(damaged, 11000) && "cam=keep\n".equals(io.files.get(cam)), "Store: damaged backup refused before writing anything");
        check(!s.restore("hello", 0), "Store: not a backup");
        check(!s.report().isEmpty() && s.report().get(0).length() > 10, "Store: report lines");
        io.failWrites = true;
        check(!s.save(turret, "z", 1, "") && !s.lastError().isEmpty(), "Store: storage failure reported");
    }

    static List<ProfileComparison.Trial> trials(int n, double err, double spread, double os, double settle, int faults) {
        List<ProfileComparison.Trial> t = new ArrayList<ProfileComparison.Trial>();
        for (int i = 0; i < n; i++) t.add(new ProfileComparison.Trial(err + (i % 2 == 0 ? spread : -spread), os, settle, i < faults));
        return t;
    }

    static void comparison() {
        ProfileComparison pc = new ProfileComparison();
        ProfileComparison.Result r = pc.compare(trials(12, 1.0, 0.3, 2, 0.4, 0), trials(5, 0.5, 0.1, 1, 0.3, 0));
        check(r.verdict == ProfileComparison.Verdict.NOT_ENOUGH_DATA, "Compare: too few trials -> no verdict");
        r = pc.compare(trials(12, 1.0, 0.3, 2, 0.4, 0), trials(12, 0.6, 0.1, 1.5, 0.35, 0));
        check(r.verdict == ProfileComparison.Verdict.ACCEPT, "Compare: better on every measure -> proposed for approval");
        r = pc.compare(trials(12, 1.0, 0.3, 2, 0.4, 0), trials(12, 0.6, 0.1, 4, 0.35, 0));
        check(r.verdict == ProfileComparison.Verdict.REJECT && r.reasons.contains("more overshoot"), "Compare: more accurate but more overshoot -> rejected");
        r = pc.compare(trials(12, 1.0, 0.3, 2, 0.4, 0), trials(12, 0.5, 0.1, 1, 0.3, 1));
        check(r.verdict == ProfileComparison.Verdict.REJECT, "Compare: any extra fault -> rejected");
    }
}
