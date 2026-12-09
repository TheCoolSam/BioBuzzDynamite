package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.scoring.JointShotOptimizer;
import org.firstinspires.ftc.teamcode.scoring.ShotSurface;
import org.firstinspires.ftc.teamcode.scoring.ShotTable;

/** Phase 3 R13/R14: joint optimizer and shooting surface on made-up (synthetic) shot data. */
public final class Phase3OptimizerScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    public static void main(String[] args) {
        stationary();
        moving();
        surface();
        fit();
        experiment();
        System.out.println("PHASE 3 OPTIMIZER CHECKS PASSED (" + passed + ")");
    }

    static ShotTable table() {
        ShotTable t = new ShotTable();
        t.put(BallType.POLLEN, 48, 3000, 0.40);
        t.put(BallType.POLLEN, 96, 3600, 0.55);
        return t;
    }

    static JointShotOptimizer.Request still(double range) {
        JointShotOptimizer.Request q = new JointShotOptimizer.Request();
        q.type = BallType.POLLEN; q.rangeIn = range; q.turretDeg = 0; q.currentRpm = 3000; q.currentHood = 0.4;
        return q;
    }

    static void stationary() {
        JointShotOptimizer o = new JointShotOptimizer(new JointShotOptimizer.Config(), table(), null);
        JointShotOptimizer.Plan p = o.plan(still(72));
        check(p.allowed && p.source == JointShotOptimizer.Source.TABLE && Math.abs(p.rpm - 3300) < 1 && Math.abs(p.hood - 0.475) < 1e-6, "Optimizer: stationary = blended table value: " + p.describe());
        check(p.readySec > 0 && p.readySec < 1, "Optimizer: ready time from rpm slew / hood travel");
        p = o.plan(still(130));
        check(!p.allowed && p.why.contains("outside the measured shots") && Double.isFinite(p.rpm), "Optimizer: beyond the table = no automatic shot (manual still gets settings)");
        p = o.plan(still(100));
        check(p.allowed, "Optimizer: within the envelope margin is fine");
        JointShotOptimizer.Request q = still(72); q.type = BallType.NECTAR;
        check(!o.plan(q).allowed, "Optimizer: no nectar map and no bench values -> no automatic shot");
        o.benchFallback(3100, 3300, 0.45);
        p = o.plan(q);
        check(p.allowed && p.source == JointShotOptimizer.Source.BENCH_FALLBACK && p.rpm == 3300, "Optimizer: bench fallback, labelled, stationary");
        q.vLeft = 10;
        check(!o.plan(q).allowed, "Optimizer: bench fallback never for moving shots");
        check(!o.plan(still(Double.NaN)).allowed, "Optimizer: no distance -> blocked");
        q = still(72); q.rpmScale = 1.02;
        check(Math.abs(o.plan(q).rpm - 3366) < 1, "Optimizer: driver rpm trim applied");
    }

    static void moving() {
        JointShotOptimizer.Config c = new JointShotOptimizer.Config();
        JointShotOptimizer o = new JointShotOptimizer(c, table(), null);
        JointShotOptimizer.Request q = still(72);
        q.vLeft = 10;
        JointShotOptimizer.Plan p = o.plan(q);
        check(!p.allowed && p.why.contains("not calibrated"), "Optimizer: moving without a calibrated flight model -> stop to shoot (" + p.why + ")");
        c.moving.ballSpeedInPerSec = 200; c.moving.releaseDelaySec = 0.1;
        p = o.plan(q);
        check(p.allowed && p.moving && p.aimLeftDeg < -1, "Optimizer: strafing left -> aim right of the target: " + p.describe());
        check(p.evaluations <= c.maxIterations * JointShotOptimizer.CANDIDATES, "Optimizer: bounded work");
        q.vLeft = 0; q.vForward = 12;
        p = o.plan(q);
        check(p.allowed && p.effectiveRangeIn < 72 - 3 && Math.abs(p.aimLeftDeg) < 0.5, "Optimizer: driving toward the target -> shorter effective distance, no side lead");
        q.vForward = 40;
        check(!o.plan(q).allowed, "Optimizer: faster than the validated motion envelope -> blocked");
    }

    /** Made region centred at 3350 rpm / 0.475 hood at 72 in; the table says 3300 (near the edge). */
    static ShotSurface synthetic(double centreRpm) {
        ShotSurface s = new ShotSurface();
        for (double r = 60; r <= 84; r += 6)
            for (double rpm = 2900; rpm <= 3900; rpm += 50)
                for (double h = 0.37; h <= 0.581; h += 0.015) {
                    double centre = centreRpm + (r - 72) * 12.5;
                    boolean made = Math.abs(rpm - centre) <= 220 && Math.abs(h - 0.475) <= 0.06;
                    s.add(new ShotSurface.Trial(BallType.POLLEN, r, rpm, h, 0.5, 0, made ? ShotSurface.Outcome.MADE : rpm > centre ? ShotSurface.Outcome.LONG : ShotSurface.Outcome.SHORT, Double.NaN, Double.NaN));
                }
        return s;
    }

    static void surface() {
        ShotSurface s = synthetic(3500);
        JointShotOptimizer o = new JointShotOptimizer(new JointShotOptimizer.Config(), table(), s);
        JointShotOptimizer.Plan p = o.plan(still(72));
        double tableRel = s.reliability(BallType.POLLEN, 72, 3300, 0.475);
        check(p.source == JointShotOptimizer.Source.SURFACE && p.reliability > tableRel + 0.05, "Optimizer: moves into the middle of the forgiving region (" + p.describe() + ", table " + tableRel + ")");
        check(Math.abs(p.rpm - 3500) <= 220, "Optimizer: chosen rpm inside the made band");
        // Table already central: keep it (no needless rpm change).
        JointShotOptimizer o2 = new JointShotOptimizer(new JointShotOptimizer.Config(), table(), synthetic(3300));
        JointShotOptimizer.Request q = still(72); q.currentRpm = 3300;
        p = o2.plan(q);
        check(Math.abs(p.rpm - 3300) <= 3300 * 0.031, "Optimizer: equally forgiving -> stays near the current rpm (" + p.rpm + ")");
        JointShotOptimizer.Config off = new JointShotOptimizer.Config(); off.useSurface = false;
        check(new JointShotOptimizer(off, table(), s).plan(still(72)).source == JointShotOptimizer.Source.TABLE, "Optimizer: surface feature flag off -> table only");
        check(!s.inHull(BallType.POLLEN, 72, 4000, 0.475), "Surface: no extrapolation outside the tested rpm");
        ShotSurface rt = ShotSurface.fromCsv(s.toCsv());
        check(rt.count(BallType.POLLEN) == s.count(BallType.POLLEN), "Surface: CSV round trip");
    }

    static void experiment() {
        org.firstinspires.ftc.teamcode.scoring.ShooterExperiment e = new org.firstinspires.ftc.teamcode.scoring.ShooterExperiment(new org.firstinspires.ftc.teamcode.scoring.ShooterExperiment.Config());
        ShotSurface empty = new ShotSurface();
        org.firstinspires.ftc.teamcode.scoring.ShooterExperiment.Next n = e.next(empty, table(), BallType.POLLEN, 72, 3000, 0.4);
        check(Math.abs(n.rpm - 3300) < 1 && n.why.contains("validated"), "Setup 8: first trial = the validated table setting");
        ShotSurface s = synthetic(3500);
        for (int i = 0; i < 30; i++) {
            n = e.next(s, table(), BallType.POLLEN, 72, 3000, 0.4);
            check(Math.abs(n.rpm - 3300) <= 330 + 1e-6 && Math.abs(n.hood - 0.475) <= 0.08 + 1e-9, "Setup 8: suggestions stay inside the safety bounds");
            s.add(new ShotSurface.Trial(BallType.POLLEN, 72, n.rpm, n.hood, 0.5, 0, ShotSurface.Outcome.MADE, 0, Double.NaN));
        }
        check(org.firstinspires.ftc.teamcode.scoring.ShooterExperiment.promote(empty, table(), BallType.POLLEN, 72, 0.1, 4) == null, "Setup 8: no data -> no proposal");
        double[] prop = org.firstinspires.ftc.teamcode.scoring.ShooterExperiment.promote(synthetic(3500), table(), BallType.POLLEN, 72, 0.1, 4);
        check(prop != null && prop[0] > 3300 && prop[2] > prop[3], "Setup 8: proposes a more forgiving setting from the surface");
    }

    static void fit() {
        ShotSurface s = new ShotSurface();
        // Binary labels only: never fitted.
        for (int i = 0; i < 20; i++) s.add(new ShotSurface.Trial(BallType.POLLEN, 72, 3000 + i * 30, 0.45, 0.5, 0, i % 2 == 0 ? ShotSurface.Outcome.LONG : ShotSurface.Outcome.SHORT, Double.NaN, Double.NaN));
        check(!s.fit(BallType.POLLEN).usable(), "Fit: long/short labels alone do not make a model");
        // Measured: reach = 10 + 0.02*rpm + 20*hood, plus one gross outlier.
        ShotSurface m = new ShotSurface();
        int k = 0;
        for (double rpm = 2800; rpm <= 3600; rpm += 100) for (double h = 0.4; h <= 0.5; h += 0.05) {
            double reach = 10 + 0.02 * rpm + 20 * h;
            double range = 70;
            m.add(new ShotSurface.Trial(BallType.POLLEN, range, rpm, h, 0.5, 0, ShotSurface.Outcome.MISS, reach - range + ((k++ % 4) - 1.5) * 0.4, Double.NaN));   // noise not aligned with the hood grid
        }
        m.add(new ShotSurface.Trial(BallType.POLLEN, 70, 3000, 0.45, 0.5, 0, ShotSurface.Outcome.MISS, 40, Double.NaN));
        ShotSurface.Fit f = m.fit(BallType.POLLEN);
        check(f.usable() && Math.abs(f.b - 0.02) < 0.002 && Math.abs(f.c - 20) < 3, "Fit: robust least squares recovers the model despite an outlier: " + f.describe());
        check(Math.abs(f.rpmFor(80, 0.45) - (80 - 10 - 9) / 0.02) < 60, "Fit: rpm for a distance");
    }
}
