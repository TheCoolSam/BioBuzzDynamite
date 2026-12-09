package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.setup.MatchSettings;
import org.firstinspires.ftc.teamcode.vision.hive.CameraPoseCorrector;
import org.firstinspires.ftc.teamcode.vision.hive.HiveState;

import java.util.Random;

/**
 * Desktop checks for camera position resets. A simulated Pinpoint error d (inches) makes the HIVE appear at H + d;
 * each correction moves d by the nudge, exactly as MatchOdometry.nudge does on the robot.
 */
public final class CameraPoseScenarios {
    private static int passed;
    private static int seq;
    private static final double HX = 100, HY = 40;

    private static void check(boolean ok, String what) {
        if (!ok) throw new AssertionError("FAILED: " + what);
        passed++;
    }

    private static CameraPoseCorrector.Sighting see(double dx, double dy, double noise, Random r) {
        CameraPoseCorrector.Sighting s = new CameraPoseCorrector.Sighting();
        s.seq = ++seq; s.cell = 0; s.tags = 3; s.state = HiveState.FAR_UP; s.rangeIn = 60;
        s.fx = HX + dx + noise * r.nextGaussian();
        s.fy = HY + dy + noise * r.nextGaussian();
        return s;
    }

    /** Runs n clear sightings with Pinpoint error {dx, dy}; returns the error left. */
    private static double[] run(CameraPoseCorrector c, double[] d, int n, double noise, Random r) {
        for (int i = 0; i < n; i++) {
            CameraPoseCorrector.Output o = c.update(see(d[0], d[1], noise, r), 2, 5, true, true, i * 0.05);
            d[0] += o.nudgeX; d[1] += o.nudgeY;
        }
        return d;
    }

    private static CameraPoseCorrector make(boolean on) {
        CameraPoseCorrector.Config k = new CameraPoseCorrector.Config();
        k.enabled = on;
        return new CameraPoseCorrector(k);
    }

    public static void main(String[] args) {
        Random r = new Random(7);

        // Settings: off by default, survives save/load, old files read as off.
        check(!new MatchSettings().cameraPoseResets, "camera position resets OFF by default");
        check(!MatchSettings.fromText("turretSign=-1\n").cameraPoseResets, "old settings file: OFF");
        MatchSettings on = new MatchSettings();
        on.cameraPoseResets = true;
        check(MatchSettings.fromText(on.toText()).cameraPoseResets, "ON survives save/load");

        // Learning, then a steady robot with no slip: never moves Pinpoint.
        CameraPoseCorrector c = make(true);
        double[] d = run(c, new double[]{0, 0}, 300, 0.7, r);
        check(c.corrections() == 0 && d[0] == 0 && d[1] == 0, "no slip + camera noise: no corrections");

        // A 6 in slip: confirmed, then closed gently in small steps.
        d = new double[]{6, 0};
        CameraPoseCorrector.Output first = null;
        int firstAt = -1;
        for (int i = 0; i < 200 && firstAt < 0; i++) {
            CameraPoseCorrector.Output o = c.update(see(d[0], d[1], 0.5, r), 2, 5, true, true, 20 + i * 0.05);
            if (o.nudgeX != 0) { first = o; firstAt = i; d[0] += o.nudgeX; d[1] += o.nudgeY; }
        }
        check(firstAt >= 4, "needs 5 agreeing readings before the first correction (got " + (firstAt + 1) + ")");
        check(Math.abs(first.nudgeX) <= 1.0 + 1e-9, "a small gap moves at most 1 in per correction");
        check(first.nudgeX < 0, "the nudge goes back toward the camera's answer");
        run(c, d, 200, 0.5, r);
        check(Math.hypot(d[0], d[1]) < 4.5, "a 6 in slip ends inside the 4 in dead band (" + Math.hypot(d[0], d[1]) + ")");

        // A big hit (20 in): confirmed, then closed faster but in capped steps.
        c = make(true);
        d = run(c, new double[]{0, 0}, 10, 0.3, r);
        d = new double[]{14, -14};
        double before = Math.hypot(d[0], d[1]);
        double biggest = 0;
        for (int i = 0; i < 40; i++) {
            CameraPoseCorrector.Output o = c.update(see(d[0], d[1], 0.5, r), 2, 5, true, true, 10 + i * 0.05);
            biggest = Math.max(biggest, Math.hypot(o.nudgeX, o.nudgeY));
            d[0] += o.nudgeX; d[1] += o.nudgeY;
        }
        check(biggest > 1.0 && biggest <= 8 + 1e-9, "a big hit closes faster, capped at 8 in a step (" + biggest + ")");
        check(Math.hypot(d[0], d[1]) < 0.5 * before, "a 20 in hit is mostly closed within 40 sightings (" + Math.hypot(d[0], d[1]) + ")");

        // Off: measures and reports, never moves anything.
        c = make(false);
        d = run(c, new double[]{0, 0}, 10, 0.3, r);
        d = new double[]{8, 0};
        CameraPoseCorrector.Output last = null;
        for (int i = 0; i < 30; i++) { last = c.update(see(d[0], d[1], 0.3, r), 2, 5, true, true, i); d[0] += last.nudgeX; }
        check(c.corrections() == 0 && d[0] == 8, "OFF: never nudges");
        check(c.gapIn() > 6 && last.status.contains("OFF"), "OFF: still shows the gap (" + c.gapIn() + ")");

        // Gates: fast driving, fast turning, one tag, untrusted turret, tipping, far away, a huge jump.
        c = make(true);
        run(c, new double[]{0, 0}, 10, 0.3, r);
        for (int i = 0; i < 20; i++) {
            CameraPoseCorrector.Sighting s = see(8, 0, 0.2, r);
            check(isZero(c.update(s, 30, 5, true, true, i)), "driving fast: no correction");
            check(isZero(c.update(see(8, 0, 0.2, r), 2, 90, true, true, i)), "turning fast: no correction");
            check(isZero(c.update(see(8, 0, 0.2, r), 2, 5, false, true, i)), "turret angle not trusted: no correction");
            check(isZero(c.update(see(8, 0, 0.2, r), 2, 5, true, false, i)), "Pinpoint not usable: no correction");
            CameraPoseCorrector.Sighting one = see(8, 0, 0.2, r); one.tags = 1;
            check(isZero(c.update(one, 2, 5, true, true, i)), "one tag: no correction");
            CameraPoseCorrector.Sighting tip = see(8, 0, 0.2, r); tip.state = HiveState.TIPPING;
            check(isZero(c.update(tip, 2, 5, true, true, i)), "HIVE tipping: no correction");
            CameraPoseCorrector.Sighting cf = see(8, 0, 0.2, r); cf.conflict = true;
            check(isZero(c.update(cf, 2, 5, true, true, i)), "orientation conflict: no correction");
            CameraPoseCorrector.Sighting far = see(8, 0, 0.2, r); far.rangeIn = 150;
            check(isZero(c.update(far, 2, 5, true, true, i)), "too far: no correction");
            check(isZero(c.update(see(50, 0, 0.2, r), 2, 5, true, true, i)), "a 50 in jump is ignored (bad tag, not a slip)");
        }
        check(c.corrections() == 0, "no gated sighting ever corrected");

        // Scattered readings (cluster switching, bad poses) never confirm.
        c = make(true);
        run(c, new double[]{0, 0}, 10, 0.3, r);
        double[] drift = {0, 0};
        for (int i = 0; i < 400; i++) {
            double a = r.nextDouble() * 2 * Math.PI;
            CameraPoseCorrector.Output o = c.update(see(8 * Math.cos(a), 8 * Math.sin(a), 0.2, r), 2, 5, true, true, i);
            drift[0] += o.nudgeX; drift[1] += o.nudgeY;
        }
        check(c.corrections() <= 2, "8 in gaps in random directions almost never confirm (" + c.corrections() + ")");
        check(Math.hypot(drift[0], drift[1]) <= 2, "and never drag Pinpoint anywhere (" + Math.hypot(drift[0], drift[1]) + ")");

        // A new HIVE orientation (after a tip) gets its own reference: it relearns, it does not 'correct'.
        c = make(true);
        run(c, new double[]{0, 0}, 10, 0.3, r);
        for (int i = 0; i < 30; i++) {
            CameraPoseCorrector.Sighting s = see(10, 3, 0.3, r); s.state = HiveState.AUDIENCE_UP;
            check(isZero(c.update(s, 2, 5, true, true, i)), "new orientation's shifted cluster is learned, not corrected");
        }
        // Each cluster is its own reference too.
        for (int i = 0; i < 30; i++) {
            CameraPoseCorrector.Sighting s = see(-15, 4, 0.3, r); s.cell = 1;
            check(isZero(c.update(s, 2, 5, true, true, i)), "another cluster is learned separately");
        }

        // An odometry re-zero forgets every reference (they are in the old frame).
        c.forget();
        check(!Double.isFinite(c.gapIn()), "re-zero clears the gap");
        for (int i = 0; i < 4; i++) check(isZero(c.update(see(30, 0, 0.3, r), 2, 5, true, true, i)), "after a re-zero it relearns first");

        System.out.println("CAMERA POSITION CHECKS PASSED (" + passed + ")");
    }

    private static boolean isZero(CameraPoseCorrector.Output o) { return o.nudgeX == 0 && o.nudgeY == 0; }
}
