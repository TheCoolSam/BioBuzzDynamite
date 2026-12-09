package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.analytics.LoopProfiler;
import org.firstinspires.ftc.teamcode.analytics.MatchLog;
import org.firstinspires.ftc.teamcode.analytics.ThroughputMonitor;
import org.firstinspires.ftc.teamcode.analytics.VisionReplay;
import org.firstinspires.ftc.teamcode.analytics.ZoneAdvisor;
import org.firstinspires.ftc.teamcode.match.AllianceColor;
import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.scoring.JointShotOptimizer;
import org.firstinspires.ftc.teamcode.vision.hive.CameraGeometry;
import org.firstinspires.ftc.teamcode.vision.hive.HiveTargeting;
import org.firstinspires.ftc.teamcode.vision.hive.PoseHistory;
import org.firstinspires.ftc.teamcode.vision.hive.TagObservation;

import java.util.List;

/** Phase 3 R15-R19: moving-shot gates, throughput, zone advice, logs + deterministic replay, loop profiling. */
public final class Phase3AnalyticsScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    public static void main(String[] args) {
        movingGates();
        throughput();
        zones();
        logAndReplay();
        profiler();
        System.out.println("PHASE 3 ANALYTICS CHECKS PASSED (" + passed + ")");
    }

    static void movingGates() {
        JointShotOptimizer.Config c = new JointShotOptimizer.Config();
        c.moving.ballSpeedInPerSec = 200; c.moving.releaseDelaySec = 0.1;
        JointShotOptimizer o = new JointShotOptimizer(c, Phase3OptimizerScenarios.table(), null);
        JointShotOptimizer.Request q = Phase3OptimizerScenarios.still(72);
        q.vLeft = 8; q.vForward = 8;
        JointShotOptimizer.Plan p = o.plan(q);
        check(!p.allowed && p.why.contains("combined"), "R15: combined motion blocked until validated (" + p.why + ")");
        c.combinedValidated = true;
        check(o.plan(q).allowed, "R15: allowed once combined motion is validated");
        c.maxStrafeInPerSec = 5;
        check(!o.plan(q).allowed && o.plan(q).why.contains("strafing"), "R15: per-axis envelope (strafe validated only to 5 in/s)");
        c.maxStrafeInPerSec = Double.NaN;
        q.bearingSigmaDeg = 6;
        p = o.plan(q);
        check(!p.allowed && p.why.contains("uncertain") && p.missRadiusIn > c.maxMissIn, "R15: large bearing uncertainty -> miss region too big -> blocked");
        q.bearingSigmaDeg = 0.5;
        p = o.plan(q);
        check(p.allowed && p.missRadiusIn < c.maxMissIn, "R15: small uncertainty passes the miss-region check (" + p.missRadiusIn + ")");
        check(!c.predictiveRelease, "R15: predictive (early) release is OFF by default");
    }

    static void throughput() {
        ThroughputMonitor m = new ThroughputMonitor();
        double t = 0;
        for (int shot = 0; shot < 5; shot++) {
            for (int i = 0; i < 50; i++) { t += 0.02; m.update(t, "VERIFY_READINESS", "flywheel speed (2900 / 3300 rpm)", true, false); }
            for (int i = 0; i < 10; i++) { t += 0.02; m.update(t, "VERIFY_READINESS", "aiming (2." + i + " deg off, need 1.0)", true, false); }
            for (int i = 0; i < 5; i++) { t += 0.02; m.update(t, "FEED_ONE_BALL", "", true, false); }
            t += 0.02; m.update(t, "CONFIRM_EXIT", "", true, true);
        }
        check(m.shots() == 5 && Math.abs(m.meanIntervalSec() - 1.32) < 0.05, "R16: shots and interval measured (" + m.meanIntervalSec() + ")");
        check(m.bottleneck().equals("wait: flywheel speed"), "R16: measured bottleneck = flywheel spin-up (" + m.bottleneck() + ")");
        check(new ThroughputMonitor().describe().contains("no shots"), "R16: nothing claimed before data");
    }

    static void zones() {
        double[] env = {48, 96};
        check(ZoneAdvisor.advise(120, env, 0, 120).contains("closer"), "R17: too far -> closer");
        check(ZoneAdvisor.advise(30, env, 0, 120).contains("back up"), "R17: too close -> back up");
        check(ZoneAdvisor.advise(72, env, 0, 120).isEmpty(), "R17: middle of the envelope -> no tip");
        check(ZoneAdvisor.advise(72, env, 100, 120).contains("LEFT"), "R17: turret near its left limit -> turn the robot left");
        check(ZoneAdvisor.advise(72, null, 0, 120).isEmpty(), "R17: no envelope -> no advice invented");
    }

    static void logAndReplay() {
        CameraGeometry g = Phase2VisionScenarios.geo();
        MatchLog log = new MatchLog("test", 50, 400, 100);
        HiveTargeting live = new HiveTargeting(new HiveTargeting.Config(), Phase2VisionScenarios.cal(true));
        PoseHistory h = new PoseHistory(400);
        double t = 0;
        double[] liveAngles = new double[40];
        for (int i = 0; i < 40; i++) {
            double x = i * 0.5, turret = 10 * Math.sin(i * 0.2);
            for (int k = 0; k < 2; k++) { t += 0.02; h.add(t, x, 0, 0, turret); log.pose(t, x, 0, 0, turret); }
            double cap = t - 0.03;
            List<TagObservation> f = Phase2VisionScenarios.frame(g, x, 0, 0, 10 * Math.sin(i * 0.2), Phase2VisionScenarios.UP_TILT, Phase2VisionScenarios.DOWN_TILT, null, cap);
            log.frame(cap, i, t, f);
            liveAngles[i] = live.update(f, cap, i, t, h, new double[]{x, 0, 0, turret}, true, AllianceColor.RED).turretAngleDeg;
            log.sample(t, new double[]{t, x}, new String[]{"TRACKING"});
        }
        check(log.samples() == 40 && log.frames() == 40, "R18: buffers hold the match");
        MatchLog small = new MatchLog("cap", 5, 5, 5);
        for (int i = 0; i < 20; i++) small.pose(i, i, 0, 0, 0);
        check(small.poses() == 5 && MatchLog.parsePoses(small.toCsv()).get(0)[0] == 15, "R18: ring buffers are bounded and keep the newest");
        String csv = log.toCsv();
        check(csv.startsWith("#MATCH,test") && csv.contains("\nS,"), "R18: one CSV with record types");
        List<HiveTargeting.Result> rep = VisionReplay.run(csv, Phase2VisionScenarios.cal(true), new HiveTargeting.Config(), AllianceColor.RED, 0.0);
        check(rep.size() == 40, "R18: every frame replayed");
        int same = 0, finite = 0;
        for (int i = 0; i < 40; i++) {
            double a = rep.get(i).turretAngleDeg;
            if (Double.isFinite(a)) finite++;
            if (Double.isFinite(a) && Double.isFinite(liveAngles[i]) && Math.abs(a - liveAngles[i]) < 0.05) same++;
        }
        check(finite > 30 && same >= finite - 1, "R18: replay reproduces the live targeting (" + same + "/" + finite + ")");
        List<HiveTargeting.Result> rep2 = VisionReplay.run(csv, Phase2VisionScenarios.cal(true), new HiveTargeting.Config(), AllianceColor.RED, 0.0);
        boolean det = true;
        for (int i = 0; i < 40; i++) det &= Double.compare(rep.get(i).turretAngleDeg, rep2.get(i).turretAngleDeg) == 0;
        check(det, "R18: replay is deterministic");
    }

    static void profiler() {
        LoopProfiler p = new LoopProfiler("a", "b");
        for (int i = 0; i < 100; i++) { p.loopStart(i * 0.02); p.record(0, 1.0); p.record(1, 5.0); }
        check(Math.abs(p.loopMeanMs() - 20) < 0.5 && p.jitterMs() < 0.5, "R19: loop period and jitter");
        check(p.slowest().equals("b") && p.sectionMeanMs(1) > 4, "R19: slowest section named");
        check(p.describe().contains("loop 20 ms"), "R19: telemetry line");
    }
}
