package org.firstinspires.ftc.teamcode.scoring;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * One line per released ball, written to a CSV on the Control Hub after the match so calibration can use real data.
 * Pure logic (the OpMode writes the text). A RELEASE (ball left / rpm dip) is not a SCORE: the outcome column is only
 * filled when driver 2 calls it, and nothing here changes competition settings by itself.
 */
public final class ShotLog {
    public static final String HEADER = "shot,time_s,ball,manual,target_cell,hive_state,robot_x,robot_y,heading_deg,speed_fwd,speed_left,turret_deg,turret_vel,"
            + "aim_err_deg,target_src,target_age_ms,distance_in,rpm_target,rpm_before,rpm_min,rpm_drop_pct,hood,compression,feeder,release_delay_s,evidence,outcome";

    public static final class Shot {
        public int id;
        public double timeSec, robotX = Double.NaN, robotY = Double.NaN, headingDeg = Double.NaN, speedFwd, speedLeft, turretDeg = Double.NaN, turretVel = Double.NaN;
        public double aimErrDeg = Double.NaN, targetAgeMs = Double.NaN, distanceIn = Double.NaN, rpmTarget, rpmBefore, rpmMin, hood = Double.NaN, compression = Double.NaN, releaseDelaySec = Double.NaN;
        public String ball = "", targetCell = "", hiveState = "", targetSource = "", feeder = "", evidence = "", outcome = "";
        public boolean manual;

        String csv() {
            return String.format(Locale.US, "%d,%.2f,%s,%s,%s,%s,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.0f,%.2f,%s,%.0f,%.1f,%.0f,%.0f,%.0f,%.1f,%.3f,%.3f,%s,%.2f,%s,%s",
                    id, timeSec, ball, manual, targetCell, hiveState, robotX, robotY, headingDeg, speedFwd, speedLeft, turretDeg, turretVel, aimErrDeg,
                    targetSource, targetAgeMs, distanceIn, rpmTarget, rpmBefore, rpmMin, rpmBefore > 0 ? 100 * (rpmBefore - rpmMin) / rpmBefore : 0,
                    hood, compression, feeder, releaseDelaySec, evidence.replace(',', ';'), outcome);
        }
    }

    private final List<Shot> shots = new ArrayList<Shot>();
    private boolean dirty;

    public Shot add(Shot s) { s.id = shots.size() + 1; shots.add(s); dirty = true; return s; }

    /** Driver 2's call for the most recent shot: "made", "missed", "long", "short", "left", "right". */
    public void outcome(String what) { if (!shots.isEmpty()) { Shot s = shots.get(shots.size() - 1); s.outcome = s.outcome.isEmpty() ? what : s.outcome + "+" + what; dirty = true; } }

    public int size() { return shots.size(); }

    public boolean takeDirty() { boolean d = dirty; dirty = false; return d; }

    public String toCsv() {
        StringBuilder b = new StringBuilder(HEADER).append('\n');
        for (Shot s : shots) b.append(s.csv()).append('\n');
        return b.toString();
    }
}
