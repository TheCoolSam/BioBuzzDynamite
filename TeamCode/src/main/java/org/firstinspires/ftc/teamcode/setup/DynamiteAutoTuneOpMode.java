package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.ConfigStore;

import java.util.List;
import java.util.Map;

/**
 * Dynamite AutoTune (Phase 3 R09): the hub for every calibration. It NEVER moves the robot: it reads the versioned
 * config store, says what is missing / stale / corrupt and which Setup OpMode fixes it, in the Quick Tune or Full
 * Tune order, and manages the store. Gamepad 1:
 * <ul>
 *   <li>L1 / R1: page (TUNE ORDER, FILES, HARDWARE, BACKUP).</li>
 *   <li>D-pad up / down: select a line.</li>
 *   <li>FILES: Create + Square = roll the selected file back to its last known good copy (press twice to confirm).</li>
 *   <li>HARDWARE: Create + Cross = "we changed this part" (press twice): only the files that depend on it go STALE.</li>
 *   <li>Create + Triangle: competition lock on/off (press twice). Locked = no Setup OpMode can change any config.</li>
 *   <li>BACKUP: Options = export everything to {@value #BACKUP}; Create + Options = restore it (press twice).</li>
 * </ul>
 */
// Hidden from the Driver Hub list (Dec 2026, easier tuning): Pre-Match Check shows what is missing; hidden to keep the list short. Delete this line to show it again.
@com.qualcomm.robotcore.eventloop.opmode.Disabled
@TeleOp(name = "Dynamite AutoTune (config hub)", group = "Setup")
public final class DynamiteAutoTuneOpMode extends LinearOpMode {
    public static final String BACKUP = "biobuzz_backup_latest.txt";
    private static final String[] PAGES = {"TUNE ORDER", "FILES", "HARDWARE", "BACKUP"};

    /** Quick Tune: the minimum for a competition robot, in order. Full Tune adds the optional rows. */
    static final String[][] ORDER = {
            {"Setup 1: Robot Self-Check", "", "wiring, motors, directions"},
            {"BIOBUZZ Tuning", "biobuzz_match.txt", "odometry pods, signs"},
            {"Setup 7: Intake + Transfer + Feeder", "biobuzz_mechanisms.txt", "ball path architecture, powers, timings"},
            {"Setup 4b: CR Turret (250 deg)", "biobuzz_turret_setup.txt", "turret feedback, limits, gains"},
            {"Setup 6: Vision Calibration", "biobuzz_hive_calibration.txt", "camera + HIVE teaching"},
            {"Setup 5: Compression Calibration", "biobuzz_compression.txt", "compression positions"},
            {"Setup 3: Shot Map Wizard", "biobuzz_shots_pollen.csv", "shots (full tune)"},
            {"Setup 2: Color Sensor Teach", "biobuzz_ball_colors.txt", "ball colours (full tune)"},
    };

    private final boolean[] was = new boolean[12];
    private int page, line;
    private String msg = "", armed = "";
    private double armedAt;

    @Override
    public void runOpMode() {
        ConfigStore store = BringUpStorage.store();
        telemetry.addLine("Dynamite AutoTune: read-only config hub. Nothing moves. START.");
        telemetry.update();
        waitForStart();
        while (opModeIsActive()) {
            double now = getRuntime();
            if (press(0, gamepad1.left_bumper)) { page = (page + PAGES.length - 1) % PAGES.length; line = 0; }
            if (press(1, gamepad1.right_bumper)) { page = (page + 1) % PAGES.length; line = 0; }
            if (press(2, gamepad1.dpad_up)) line = Math.max(0, line - 1);
            if (press(3, gamepad1.dpad_down)) line++;
            boolean create = gamepad1.back;

            if (press(4, create && gamepad1.y) && confirm("lock", now)) {
                boolean on = !store.locked();
                msg = store.setLocked(on, System.currentTimeMillis()) ? (on ? "COMPETITION LOCK ON" : "lock off: configs can change") : "could not change the lock";
            }
            telemetry.addData("Page", "%s   (L1/R1)   lock: %s", PAGES[page], store.locked() ? "ON" : "off");

            if (page == 0) {
                Map<String, ConfigStore.Record> m = store.manifest();
                boolean nextShown = false;
                for (String[] step : ORDER) {
                    ConfigStore.Status s = step[1].isEmpty() ? null : store.status(step[1]);
                    String mark = s == null ? "run" : s == ConfigStore.Status.OK ? "ok" : s.name();
                    if (!nextShown && s != null && s != ConfigStore.Status.OK) { telemetry.addData("NEXT", "%s (%s)", step[0], step[2]); nextShown = true; }
                    telemetry.addLine(String.format("%-9s %s: %s", mark, step[0], step[2]));
                }
                if (!nextShown) telemetry.addLine("Every tracked file is OK. Run the pre-match check before each match.");
                telemetry.addData("Tracked files", m.size());
            } else if (page == 1) {
                List<String> rep = store.report();
                line = Math.min(line, rep.size() - 1);
                for (int i = 0; i < rep.size(); i++) telemetry.addLine((i == line ? "> " : "  ") + rep.get(i));
                String file = ConfigStore.KNOWN.get(line).file;
                if (press(5, create && gamepad1.x) && confirm("rollback " + file, now))
                    msg = store.rollback(file, System.currentTimeMillis()) ? "rolled back " + file + ": restart OpModes" : "rollback failed: " + store.lastError();
                telemetry.addLine("Create + Square twice = roll the selected file back");
            } else if (page == 2) {
                Map<ConfigStore.Hardware, Integer> hw = store.hardware();
                ConfigStore.Hardware[] all = ConfigStore.Hardware.values();
                line = Math.min(line, all.length - 1);
                for (int i = 0; i < all.length; i++) telemetry.addLine(String.format("%s%s rev %d: %s", i == line ? "> " : "  ", all[i], hw.get(all[i]), all[i].what));
                if (press(6, create && gamepad1.a) && confirm("bump " + all[line], now))
                    msg = store.bumpHardware(all[line]) ? all[line] + " marked changed: dependent files are now STALE" : "could not save: " + store.lastError();
                telemetry.addLine("Create + Cross twice = we changed this part");
            } else {
                if (press(7, gamepad1.options && !create)) {
                    String b = store.backup();
                    boolean ok = BringUpStorage.write(BACKUP, b) && BringUpStorage.write("biobuzz_backup_" + System.currentTimeMillis() / 1000 + ".txt", b);
                    msg = ok ? "backup saved (" + b.length() + " chars): " + BACKUP : "backup failed: " + BringUpStorage.lastError();
                }
                if (press(8, gamepad1.options && create) && confirm("restore", now)) {
                    String b = BringUpStorage.read(BACKUP);
                    msg = store.restore(b, System.currentTimeMillis()) ? "restored from " + BACKUP + ": restart OpModes" : "restore failed: " + store.lastError();
                }
                telemetry.addLine("Options = export everything. Create + Options twice = restore " + BACKUP);
                telemetry.addLine("Files are in the Control Hub's FIRST/settings folder (copy them off with the REV Hardware Client or adb).");
            }
            if (!armed.isEmpty()) telemetry.addData("CONFIRM", "press again within 3 s to " + armed);
            if (!msg.isEmpty()) telemetry.addData("Result", msg);
            telemetry.update();
        }
    }

    /** Two-press confirmation for anything that changes the store. */
    private boolean confirm(String what, double now) {
        if (what.equals(armed) && now - armedAt <= 3) { armed = ""; return true; }
        armed = what; armedAt = now; msg = "";
        return false;
    }

    private boolean press(int i, boolean b) { boolean p = b && !was[i]; was[i] = b; return p; }
}
