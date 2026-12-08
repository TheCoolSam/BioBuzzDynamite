package org.firstinspires.ftc.teamcode.analytics;

import org.firstinspires.ftc.teamcode.match.AllianceColor;
import org.firstinspires.ftc.teamcode.vision.hive.HiveCalibration;
import org.firstinspires.ftc.teamcode.vision.hive.HiveTargeting;
import org.firstinspires.ftc.teamcode.vision.hive.PoseHistory;

import java.util.ArrayList;
import java.util.List;

/**
 * Phase 3 R18: deterministic SOFTWARE replay of recorded camera frames + poses through HIVE targeting (old or new
 * code, any calibration). Never replays motor commands. Each frame is evaluated at the loop time it was used live
 * (plus an optional extra processing delay), with every pose recorded up to then.
 */
public final class VisionReplay {
    public static List<HiveTargeting.Result> run(String csv, HiveCalibration cal, HiveTargeting.Config cfg, AllianceColor alliance, double processingSec) {
        List<double[]> poses = MatchLog.parsePoses(csv);
        List<MatchLog.Frame> frames = MatchLog.parseFrames(csv);
        HiveTargeting t = new HiveTargeting(cfg, cal);
        PoseHistory h = new PoseHistory(Math.max(16, poses.size()));
        List<HiveTargeting.Result> out = new ArrayList<HiveTargeting.Result>();
        int pi = 0;
        for (MatchLog.Frame f : frames) {
            double now = (Double.isFinite(f.processedSec) ? f.processedSec : f.captureSec) + processingSec;
            double[] last = null;
            while (pi < poses.size() && poses.get(pi)[0] <= now) { double[] p = poses.get(pi++); h.add(p[0], p[1], p[2], p[3], p[4]); last = p; }
            if (last == null && pi > 0) last = poses.get(pi - 1);
            double[] robot = last == null ? new double[]{Double.NaN, Double.NaN, Double.NaN, Double.NaN} : new double[]{last[1], last[2], last[3], last[4]};
            out.add(t.update(f.tags, f.captureSec, f.frameId, now, h, robot, last != null, alliance));
        }
        return out;
    }

    private VisionReplay() { }
}
