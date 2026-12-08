package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.auto.SimpleAutoPlan;
import org.firstinspires.ftc.teamcode.auto.SimpleAutoRunner;

/** Phase 3 R12: absolute (accumulated) leg targets in the simple auto. */
public final class Phase3AutoScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    public static void main(String[] args) {
        noAccumulation();
        System.out.println("PHASE 3 AUTO CHECKS PASSED (" + passed + ")");
    }

    /** Forward 24 then strafe 12 (RED: + right). The robot drifts 3 in sideways during the forward leg. */
    static void noAccumulation() {
        SimpleAutoPlan.Config c = new SimpleAutoPlan.Config();
        c.route = SimpleAutoPlan.ROUTE_LEAVE;
        c.parkForwardIn = 24; c.parkStrafeIn = 12;
        SimpleAutoRunner runner = new SimpleAutoRunner(SimpleAutoPlan.build(c), new SimpleAutoRunner.Params());
        double f = 50, r = -7, dt = 0.02, t = 0;
        double f0 = f, r0 = r;
        for (int i = 0; i < 2000; i++) {
            runner.measured(f, r);
            runner.wallClock(t);
            SimpleAutoRunner.Command cmd = runner.update(dt, false);
            if (cmd.done) break;
            f += cmd.y * 30 * dt;
            r += cmd.x * 24 * dt + (cmd.y != 0 ? 3.0 / (24.0 / 30) * dt : 0);   // sideways drift while driving forward
            t += dt;
        }
        check(Math.abs(f - (f0 + 24)) < 1.0, "Auto: forward leg ends at its absolute target (" + (f - f0) + ")");
        check(Math.abs(r - (r0 + 12)) < 1.0, "Auto: strafe leg corrects the drift: ends at the PLANNED spot, not drift + 12 (" + (r - r0) + ")");
    }
}
