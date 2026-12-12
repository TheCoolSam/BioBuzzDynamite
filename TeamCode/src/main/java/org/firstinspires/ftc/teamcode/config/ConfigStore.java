package org.firstinspires.ftc.teamcode.config;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.zip.CRC32;

/**
 * Phase 3 R09: versioned, recoverable configuration on the Control Hub.
 *
 * <ul>
 *   <li><b>Atomic writes</b>: new text goes to {@code name.tmp}, is read back and compared, the current file is copied
 *       to {@code name.lkg} (last known good), then the temp file is renamed over the target. A failed step leaves the
 *       old file in place.</li>
 *   <li><b>Manifest</b> ({@value #MANIFEST}): per file a version counter, CRC, save time and the hardware revisions
 *       it was made against. A file whose CRC no longer matches is CORRUPT; a file made against an older hardware
 *       revision of something it depends on is STALE (only the affected files - the dependency graph below).</li>
 *   <li><b>Competition lock</b> ({@value #LOCK}): while locked, configuration writes are refused (logs still save).</li>
 *   <li><b>Rollback</b> to the last known good copy, and a single-file backup/restore of everything.</li>
 * </ul>
 * Pure logic over {@link Io}, so the same code runs in tests and on the hub ({@code BringUpStorage}).
 */
public final class ConfigStore {
    public static final String MANIFEST = "biobuzz_config_manifest.txt", LOCK = "biobuzz_competition_lock.txt",
            HARDWARE = "biobuzz_hardware_revisions.txt";

    /** Physical things whose change invalidates calibration (R09 dependency graph). */
    public enum Hardware {
        TRANSFER("transfer wheels / gearing / feeder"), TURRET("turret gearing / backend / feedback"), CAMERA("camera mounting"),
        SHOOTER("compression / hood / flywheel geometry"), ODOMETRY("odometry pods / drivetrain"), COLOR_SENSOR("colour sensor mount");
        public final String what;
        Hardware(String w) { what = w; }
    }

    /** Known configuration files, what they are, which OpMode makes them, and what hardware they depend on. */
    public static final class Entry {
        public final String file, what, madeBy;
        public final Hardware[] deps;
        public final boolean required;
        Entry(String file, String what, String madeBy, boolean required, Hardware... deps) { this.file = file; this.what = what; this.madeBy = madeBy; this.required = required; this.deps = deps; }
    }

    public static final List<Entry> KNOWN = new ArrayList<Entry>();
    static {
        KNOWN.add(new Entry("biobuzz_match.txt", "match settings (odometry, signs, aim)", "BIOBUZZ Tuning", true, Hardware.ODOMETRY));
        KNOWN.add(new Entry("biobuzz_pedro.txt", "Pedro follower constants", "Pedro tuners / BIOBUZZ Tuning", false, Hardware.ODOMETRY));
        KNOWN.add(new Entry("biobuzz_turret_setup.txt", "CR turret setup (backend, ratio, limits, gains)", "Setup 4b", false, Hardware.TURRET));
        KNOWN.add(new Entry("biobuzz_turret_feedback.txt", "positional turret feedback", "Setup 4", false, Hardware.TURRET));
        KNOWN.add(new Entry("biobuzz_hive_calibration.txt", "camera extrinsics + HIVE teaching", "Setup 6", true, Hardware.CAMERA, Hardware.TURRET));
        KNOWN.add(new Entry("biobuzz_mechanisms.txt", "intake / transfer / feeder profile + timings", "Setup 7", true, Hardware.TRANSFER));
        KNOWN.add(new Entry("biobuzz_compression.txt", "compression positions", "Setup 5", true, Hardware.SHOOTER));
        KNOWN.add(new Entry("biobuzz_launcher_setup.txt", "hood + compression endpoints", "Setup 3 step 1", false, Hardware.SHOOTER));
        KNOWN.add(new Entry("biobuzz_shots_pollen.csv", "pollen shot map", "Setup 3", false, Hardware.SHOOTER, Hardware.TRANSFER));
        KNOWN.add(new Entry("biobuzz_shots_nectar.csv", "nectar shot map", "Setup 3", false, Hardware.SHOOTER, Hardware.TRANSFER));
        KNOWN.add(new Entry("biobuzz_shot_trials.csv", "Setup 8 labelled shot trials (shooting surface)", "Setup 8", false, Hardware.SHOOTER, Hardware.TRANSFER));
        KNOWN.add(new Entry("biobuzz_match_shots.txt", "match shot table", "BIOBUZZ Tuning", false, Hardware.SHOOTER, Hardware.TRANSFER));
        KNOWN.add(new Entry("biobuzz_ball_colors.txt", "taught ball colours", "Setup 2", false, Hardware.COLOR_SENSOR));
        KNOWN.add(new Entry("biobuzz_driver_prefs.txt", "driver preferences", "BIOBUZZ Match", false));
    }

    public static Entry entry(String file) { for (Entry e : KNOWN) if (e.file.equals(file)) return e; return null; }

    /** Files that are logs or the store's own bookkeeping: never locked, never versioned. */
    public static boolean isLog(String file) {
        return file.startsWith("biobuzz_shotlog_") || file.startsWith("biobuzz_log_") || file.startsWith("biobuzz_backup_")
                || file.equals(MANIFEST) || file.equals(LOCK) || file.equals(HARDWARE) || file.endsWith(".tmp") || file.endsWith(".lkg");
    }

    /** Minimal file access (Control Hub settings folder on the robot, a map in tests). */
    public interface Io {
        String read(String name);
        boolean write(String name, String text);
        boolean rename(String from, String to);
        boolean delete(String name);
    }

    public enum Status { OK, MISSING, UNTRACKED, STALE, CORRUPT }

    public static final class Record {
        public int version;
        public long crc, savedAtMillis;
        public final Map<Hardware, Integer> revisions = new EnumMap<Hardware, Integer>(Hardware.class);
        public String note = "";
    }

    private final Io io;
    private String lastError = "";

    public ConfigStore(Io io) { this.io = io; }

    public String lastError() { return lastError; }

    // ------------------------------------------------------------------ lock
    public boolean locked() { String t = io.read(LOCK); return t != null && t.trim().startsWith("locked"); }

    public boolean setLocked(boolean on, long nowMillis) { return io.write(LOCK, (on ? "locked " : "unlocked ") + nowMillis + "\n"); }

    // ------------------------------------------------------------------ hardware revisions
    public Map<Hardware, Integer> hardware() {
        Map<Hardware, Integer> m = new EnumMap<Hardware, Integer>(Hardware.class);
        for (Hardware h : Hardware.values()) m.put(h, 0);
        String t = io.read(HARDWARE);
        if (t != null) for (String line : t.split("\n")) {
            String[] kv = line.trim().split("=");
            if (kv.length != 2) continue;
            try { m.put(Hardware.valueOf(kv[0].trim()), Integer.parseInt(kv[1].trim())); } catch (RuntimeException ignored) { }
        }
        return m;
    }

    /** The operator confirmed a physical change: every file depending on it becomes STALE (only those). */
    public boolean bumpHardware(Hardware h) {
        Map<Hardware, Integer> m = hardware();
        m.put(h, m.get(h) + 1);
        StringBuilder b = new StringBuilder("# hardware revisions (Dynamite AutoTune: bumped when the team changes the part)\n");
        for (Map.Entry<Hardware, Integer> e : m.entrySet()) b.append(e.getKey()).append('=').append(e.getValue()).append('\n');
        return io.write(HARDWARE, b.toString());
    }

    // ------------------------------------------------------------------ manifest
    public Map<String, Record> manifest() {
        Map<String, Record> m = new LinkedHashMap<String, Record>();
        String t = io.read(MANIFEST);
        if (t == null) return m;
        for (String line : t.split("\n")) {
            if (line.trim().isEmpty() || line.startsWith("#")) continue;
            String[] f = line.split("\\|", -1);
            if (f.length < 5) continue;
            try {
                Record r = new Record();
                r.version = Integer.parseInt(f[1]);
                r.crc = Long.parseLong(f[2]);
                r.savedAtMillis = Long.parseLong(f[3]);
                if (!f[4].isEmpty()) for (String kv : f[4].split(",")) { String[] p = kv.split("="); r.revisions.put(Hardware.valueOf(p[0]), Integer.parseInt(p[1])); }
                if (f.length > 5) r.note = f[5];
                m.put(f[0], r);
            } catch (RuntimeException ignored) { }
        }
        return m;
    }

    private boolean saveManifest(Map<String, Record> m) {
        StringBuilder b = new StringBuilder("# file|version|crc|savedAtMillis|hardware revisions|note\n");
        for (Map.Entry<String, Record> e : m.entrySet()) {
            Record r = e.getValue();
            b.append(e.getKey()).append('|').append(r.version).append('|').append(r.crc).append('|').append(r.savedAtMillis).append('|');
            boolean first = true;
            for (Map.Entry<Hardware, Integer> h : r.revisions.entrySet()) { if (!first) b.append(','); b.append(h.getKey()).append('=').append(h.getValue()); first = false; }
            b.append('|').append(r.note.replace('|', '/').replace('\n', ' ')).append('\n');
        }
        return io.write(MANIFEST, b.toString());
    }

    public static long crc(String text) {
        CRC32 c = new CRC32();
        try { c.update(text.getBytes("UTF-8")); } catch (java.io.UnsupportedEncodingException e) { throw new IllegalStateException(e); }
        return c.getValue();
    }

    // ------------------------------------------------------------------ write / rollback
    /**
     * Atomic, versioned save. Logs bypass the lock and the manifest.
     *
     * @return false (and {@link #lastError()}) if locked or any step failed; the old file is then untouched
     */
    public boolean save(String name, String text, long nowMillis, String note) {
        lastError = "";
        if (isLog(name)) return io.write(name, text) || fail("could not write " + name);
        if (locked()) return fail("COMPETITION LOCK is on (file biobuzz_competition_lock.txt on the Control Hub): delete that file to change " + name);
        String tmp = name + ".tmp";
        if (!io.write(tmp, text)) return fail("could not write " + tmp);
        String back = io.read(tmp);
        if (back == null || !back.equals(text)) { io.delete(tmp); return fail("read-back of " + tmp + " did not match: storage problem"); }
        String old = io.read(name);
        if (old != null && !io.write(name + ".lkg", old)) { io.delete(tmp); return fail("could not keep the last known good copy of " + name); }
        if (!io.rename(tmp, name)) {
            // Some filesystems refuse rename-over: fall back to a direct write of the verified text.
            if (!io.write(name, text)) return fail("could not replace " + name);
            io.delete(tmp);
        }
        Map<String, Record> m = manifest();
        Record r = m.containsKey(name) ? m.get(name) : new Record();
        r.version++;
        r.crc = crc(text);
        r.savedAtMillis = nowMillis;
        r.note = note == null ? "" : note;
        r.revisions.clear();
        Entry e = entry(name);
        Map<Hardware, Integer> hw = hardware();
        if (e != null) for (Hardware h : e.deps) r.revisions.put(h, hw.get(h));
        m.put(name, r);
        if (!saveManifest(m)) return fail("saved " + name + " but the manifest did not update");
        return true;
    }

    /** Put the last known good copy back (it becomes the new version; the current one becomes the LKG). */
    public boolean rollback(String name, long nowMillis) {
        String lkg = io.read(name + ".lkg");
        if (lkg == null) return fail("no last known good copy of " + name);
        return save(name, lkg, nowMillis, "rollback");
    }

    public Status status(String name) {
        String t = io.read(name);
        if (t == null) return Status.MISSING;
        Record r = manifest().get(name);
        if (r == null) return Status.UNTRACKED;
        if (r.crc != crc(t)) return Status.CORRUPT;
        Map<Hardware, Integer> hw = hardware();
        Entry e = entry(name);
        if (e != null) for (Hardware h : e.deps) {
            Integer was = r.revisions.get(h);
            if (was == null || was < hw.get(h)) return Status.STALE;
        }
        return Status.OK;
    }

    /** One line per known file: status and the exact fix. */
    public List<String> report() {
        List<String> out = new ArrayList<String>();
        for (Entry e : KNOWN) {
            Status s = status(e.file);
            String fix;
            switch (s) {
                case MISSING: fix = e.required ? "REQUIRED: run " + e.madeBy : "optional: " + e.madeBy; break;
                case STALE: fix = "hardware changed since it was made: redo " + e.madeBy; break;
                case CORRUPT: fix = "file changed outside the tools: roll back or redo " + e.madeBy; break;
                case UNTRACKED: fix = "made before versioning: re-save in " + e.madeBy + " to track it"; break;
                default: Record r = manifest().get(e.file); fix = "v" + r.version; break;
            }
            out.add(String.format(Locale.US, "%-9s %s (%s): %s", s, e.what, e.file, fix));
        }
        return out;
    }

    // ------------------------------------------------------------------ backup / restore
    /** All known files in one text (sections), for export. */
    public String backup() {
        StringBuilder b = new StringBuilder("#DYNAMITE-BACKUP v1\n");
        for (Entry e : KNOWN) {
            String t = io.read(e.file);
            if (t == null) continue;
            b.append("#FILE ").append(e.file).append(' ').append(crc(t)).append('\n').append(t);
            if (!t.endsWith("\n")) b.append('\n');
            b.append("#END\n");
        }
        return b.toString();
    }

    /** Restore from {@link #backup()} text: every section is checked (CRC) before anything is written. */
    public boolean restore(String backup, long nowMillis) {
        if (backup == null || !backup.startsWith("#DYNAMITE-BACKUP v1")) return fail("not a Dynamite backup");
        Map<String, String> files = new LinkedHashMap<String, String>();
        String[] lines = backup.split("\n", -1);
        for (int i = 1; i < lines.length; i++) {
            if (!lines[i].startsWith("#FILE ")) continue;
            String[] h = lines[i].split(" ");
            if (h.length < 3) return fail("bad backup header");
            StringBuilder t = new StringBuilder();
            int j = i + 1;
            for (; j < lines.length && !lines[j].equals("#END"); j++) t.append(lines[j]).append('\n');
            if (j >= lines.length) return fail("backup truncated in " + h[1]);
            String text = t.toString();
            long want = Long.parseLong(h[2]);
            if (crc(text) != want && crc(text.substring(0, Math.max(0, text.length() - 1))) != want) return fail("backup section " + h[1] + " is damaged");
            if (crc(text) != want) text = text.substring(0, text.length() - 1);
            if (entry(h[1]) == null) return fail("unknown file in backup: " + h[1]);
            files.put(h[1], text);
            i = j;
        }
        for (Map.Entry<String, String> f : files.entrySet()) if (!save(f.getKey(), f.getValue(), nowMillis, "restored")) return false;
        return true;
    }

    private boolean fail(String why) { lastError = why; return false; }
}
