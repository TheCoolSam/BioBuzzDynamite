package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.util.ReadWriteFile;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.scoring.BallColorClassifier;
import org.firstinspires.ftc.teamcode.scoring.LauncherSetup;
import org.firstinspires.ftc.teamcode.scoring.ShotMapSearch;

import java.io.File;

/**
 * Files the bring-up tools save on the Control Hub (they survive power cycles and app updates):
 * <ul>
 *   <li>{@value #COLORS}: the taught ball colours (Color Sensor Teach).</li>
 *   <li>{@value #LAUNCHER}: the hood and compression servo endpoints (Shot Map Wizard, step 1).</li>
 *   <li>{@value #POLLEN_SHOTS} / {@value #NECTAR_SHOTS}: the shot map, one row per distance (Shot Map Wizard).</li>
 * </ul>
 * Every read returns null when the file is missing or unreadable, so callers fall back cleanly.
 */
public final class BringUpStorage {
    public static final String COLORS = "biobuzz_ball_colors.txt";
    public static final String LAUNCHER = "biobuzz_launcher_setup.txt";
    public static final String POLLEN_SHOTS = "biobuzz_shots_pollen.csv";
    public static final String NECTAR_SHOTS = "biobuzz_shots_nectar.csv";

    public static String read(String name) {
        try {
            File f = AppUtil.getInstance().getSettingsFile(name);
            return f.exists() ? ReadWriteFile.readFile(f) : null;
        } catch (RuntimeException e) {
            RobotLog.ee("BringUp", "Could not read %s: %s", name, e.getMessage());
            return null;
        }
    }

    public static boolean write(String name, String text) {
        try {
            ReadWriteFile.writeFile(AppUtil.getInstance().getSettingsFile(name), text);
            RobotLog.ii("BringUp", "Saved %s", name);
            return true;
        } catch (RuntimeException e) {
            RobotLog.ee("BringUp", "Could not save %s: %s", name, e.getMessage());
            return false;
        }
    }

    public static BallColorClassifier colors() {
        String t = read(COLORS);
        if (t == null) return null;
        try { return BallColorClassifier.fromText(t); } catch (RuntimeException e) { RobotLog.ee("BringUp", "Bad %s: %s", COLORS, e.getMessage()); return null; }
    }

    public static LauncherSetup launcher() {
        String t = read(LAUNCHER);
        if (t == null) return null;
        try { return LauncherSetup.fromText(t); } catch (RuntimeException e) { RobotLog.ee("BringUp", "Bad %s: %s", LAUNCHER, e.getMessage()); return null; }
    }

    public static String shotsFile(BallType type) { return type == BallType.NECTAR ? NECTAR_SHOTS : POLLEN_SHOTS; }

    public static String shots(BallType type) { return read(shotsFile(type)); }

    public static int shotPoints(BallType type) { return ShotMapSearch.parse(shots(type)).size(); }

    private BringUpStorage() { }
}
