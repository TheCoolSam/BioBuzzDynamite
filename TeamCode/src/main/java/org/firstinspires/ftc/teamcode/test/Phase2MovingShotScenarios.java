package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.scoring.MovingShot;

/** Shoot-while-moving lead (pure maths). The numbers here are test inputs, not robot calibration. */
public final class Phase2MovingShotScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    public static void main(String[] args) {
        MovingShot.Config unc = new MovingShot.Config();
        MovingShot.Result r = MovingShot.solve(unc, 0, 0, 0, 0, 0, 100, 0, 0);
        check(r.allowed && r.aimLeftDeg == 0, "uncalibrated, stopped: shot allowed, no lead");
        r = MovingShot.solve(unc, 10, 0, 0, 0, 0, 100, 0, 0);
        check(!r.allowed && r.why.contains("not calibrated"), "uncalibrated, moving: stop to shoot");
        r = MovingShot.solve(unc, Double.NaN, 0, 0, 0, 0, 100, 0, 0);
        check(!r.allowed, "no odometry speed: not allowed");

        MovingShot.Config c = new MovingShot.Config();
        c.ballSpeedInPerSec = 200;
        r = MovingShot.solve(c, 0, 10, 0, 0, 0, 100, 0, 0);
        double expect = Math.toDegrees(Math.atan2(-5, 100));
        check(r.allowed && Math.abs(r.aimLeftDeg - expect) < 1e-6, "strafing left: aims right of the target (" + r.aimLeftDeg + ")");
        r = MovingShot.solve(c, 10, 0, 0, 0, 0, 100, 0, 0);
        check(Math.abs(r.aimLeftDeg) < 1e-9 && r.distanceIn < 100, "driving at the target: no sideways lead, shorter effective distance (" + r.distanceIn + ")");
        r = MovingShot.solve(c, 0, 10, 0, 90, 0, 100, 0, 0);
        check(Math.abs(r.aimLeftDeg) < 1e-9 && r.distanceIn < 100, "turret pointing left while strafing left: range shortens instead");
        r = MovingShot.solve(c, 0, 0, 30, 0, 0, 100, 6, 0);
        check(r.allowed && r.aimLeftDeg < 0, "turning left with the pivot ahead of centre: the pivot is carried left, so it aims right (" + r.aimLeftDeg + ")");
        r = MovingShot.solve(c, 30, 0, 0, 0, 0, 100, 0, 0);
        check(!r.allowed && r.why.contains("too fast"), "faster than validated: refused");
        c.scale = 0.5;
        MovingShot.Result half = MovingShot.solve(c, 0, 10, 0, 0, 0, 100, 0, 0);
        check(Math.abs(half.aimLeftDeg) < Math.abs(expect), "lead scale shrinks the lead");
        System.out.println("PHASE 2 MOVING SHOT CHECKS PASSED (" + passed + ")");
    }
}
