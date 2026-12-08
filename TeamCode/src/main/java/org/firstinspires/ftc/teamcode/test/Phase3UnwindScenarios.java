package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.turret.TurretUnwindPlanner;
import org.firstinspires.ftc.teamcode.turret.TurretUnwindPlanner.State;

/** Phase 3 R07: blind-sector planner. A simulated turret follows the command at a bounded speed. */
public final class Phase3UnwindScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    public static void main(String[] args) {
        tracking();
        rearSector();
        unwindThroughZero();
        predictive();
        reversal();
        noChatterAt180();
        modes();
        feedforward();
        System.out.println("PHASE 3 UNWIND CHECKS PASSED (" + passed + ")");
    }

    static double turret, rate, now;

    static TurretUnwindPlanner.Output step(TurretUnwindPlanner p, double bearing, double yawRate, boolean fresh) {
        double dt = 0.02;
        now += dt;
        TurretUnwindPlanner.Output o = p.update(bearing, 2, -yawRate, turret, rate, yawRate, fresh, false, false, now, dt);
        double cmd = Double.isFinite(o.commandDeg) ? o.commandDeg : turret;
        double v = Math.max(-300, Math.min(300, (cmd - turret) / dt));
        double prev = turret;
        turret += v * dt;
        rate = (turret - prev) / dt;
        check(turret >= -120.0001 && turret <= 120.0001, "Physical turret stays inside +-120 (" + turret + ")");
        return o;
    }

    static void tracking() {
        TurretUnwindPlanner p = new TurretUnwindPlanner(new TurretUnwindPlanner.Config());
        turret = 0; rate = 0; now = 0;
        TurretUnwindPlanner.Output o = null;
        for (int i = 0; i < 20; i++) o = step(p, 30, 0, true);
        check(o.state == State.TRACKING && o.shotAllowed && Math.abs(turret - 30) < 1, "Tracking: reachable target followed, shots allowed");
        for (int i = 0; i < 30; i++) o = step(p, 112, 0, true);
        check(o.state == State.APPROACHING_LIMIT && o.shotAllowed && o.nearLimit, "Tracking: near the limit flagged, still shootable");
    }

    static void rearSector() {
        TurretUnwindPlanner p = new TurretUnwindPlanner(new TurretUnwindPlanner.Config());
        turret = 100; rate = 0; now = 0;
        TurretUnwindPlanner.Output o = null;
        for (int i = 0; i < 30; i++) o = step(p, 150, 0, false);
        check(o.state == State.LIMIT_HOLD && !o.shotAllowed && Math.abs(turret - 120) < 0.5, "Rear sector: hold the latched endpoint, no shot");
        check(o.why.contains("out of turret reach"), "Rear sector: driver told why");
        for (int i = 0; i < 30; i++) o = step(p, -170, 0, false);
        check(o.state == State.LIMIT_HOLD && turret > 119, "Rear sector: crossing +-180 numerically alone never unwinds");
    }

    static void unwindThroughZero() {
        TurretUnwindPlanner p = new TurretUnwindPlanner(new TurretUnwindPlanner.Config());
        turret = 120; rate = 0; now = 0;
        TurretUnwindPlanner.Output o = null;
        for (int i = 0; i < 40; i++) o = step(p, 160, 0, false);   // latch +side at the endpoint
        // Driver has turned: target now at -110 (reachable on the other side).
        boolean sawUnwind = false, crossedZero = false, shotDuring = false;
        double minSeen = 999;
        for (int i = 0; i < 120; i++) {
            o = step(p, -110, 0, i > 60);
            if (o.state == State.UNWINDING) sawUnwind = true;
            if ((o.state == State.UNWINDING || o.state == State.REACQUIRING) && o.shotAllowed) shotDuring = true;
            minSeen = Math.min(minSeen, turret);
            if (Math.abs(turret) < 5) crossedZero = true;
        }
        check(sawUnwind && crossedZero, "Unwind: +120 -> -110 travels through zero (-230 deg physical)");
        check(!shotDuring, "Unwind: shots blocked while unwinding and reacquiring");
        check(!TurretUnwindPlanner.blocksShot(o.state) && o.shotAllowed && Math.abs(turret + 110) < 1, "Unwind: reacquired with a fresh frame -> tracking (" + o.state + " " + turret + " side " + o.side + ")");
        check(minSeen >= -120.0001, "Unwind: never past the far limit");
    }

    static void predictive() {
        TurretUnwindPlanner p = new TurretUnwindPlanner(new TurretUnwindPlanner.Config());
        turret = 120; rate = 0; now = 0;
        TurretUnwindPlanner.Output o = null;
        for (int i = 0; i < 40; i++) o = step(p, 140, 0, false);
        // Chassis turning right at 240 deg/s: the bearing sweeps +140 -> 180 -> -180 -> ... toward the right side.
        double b = 140;
        boolean early = false;
        double bAtEarly = Double.NaN;
        for (int i = 0; i < 60; i++) {
            b = TurretUnwindPlanner_wrap(b + 240 * 0.02);
            o = step(p, b, -240, false);
            if (o.state == State.UNWIND_PREPARE && !early) { early = true; bAtEarly = b; }
        }
        check(early, "Predictive: early unwind starts while the target is still in the rear sector");
        check(!(bAtEarly >= -120 && bAtEarly <= 120), "Predictive: it started BEFORE the target was reachable (" + bAtEarly + ")");
    }

    static void reversal() {
        TurretUnwindPlanner p = new TurretUnwindPlanner(new TurretUnwindPlanner.Config());
        turret = 120; rate = 0; now = 0;
        TurretUnwindPlanner.Output o = null;
        for (int i = 0; i < 40; i++) o = step(p, 140, 0, false);
        double b = 140;
        int i = 0;
        while (p.state() != State.UNWIND_PREPARE && i++ < 100) { b = TurretUnwindPlanner_wrap(b + 240 * 0.02); o = step(p, b, -240, false); }
        check(p.state() == State.UNWIND_PREPARE, "Reversal: early unwind under way");
        // Driver reverses.
        b = TurretUnwindPlanner_wrap(b - 240 * 0.02);
        o = step(p, b, 200, false);
        check(o.state == State.LIMIT_HOLD && o.side == 1, "Reversal: driver reverses -> early unwind cancelled, back to the old side");
        for (int k = 0; k < 40; k++) o = step(p, 150, 0, false);
        check(turret > 119, "Reversal: turret returns to the latched endpoint");
    }

    static void noChatterAt180() {
        TurretUnwindPlanner p = new TurretUnwindPlanner(new TurretUnwindPlanner.Config());
        turret = 120; rate = 0; now = 0;
        int switches = 0, lastSide = 0;
        TurretUnwindPlanner.Output o;
        for (int i = 0; i < 200; i++) {
            double b = (i % 2 == 0) ? 179 : -179;
            o = step(p, b, 0, false);
            if (lastSide != 0 && o.side != lastSide) switches++;
            lastSide = o.side;
        }
        check(switches == 0, "No chatter: a target dithering across +-180 never flips sides");
        // Dithering near the far limit edge (-118/-125) for less than the dwell: no switch.
        p = new TurretUnwindPlanner(new TurretUnwindPlanner.Config());
        turret = 120; now = 0;
        for (int i = 0; i < 40; i++) step(p, 150, 0, false);
        switches = 0; lastSide = 1;
        for (int i = 0; i < 100; i++) { o = step(p, i % 2 == 0 ? -115 : -125, 0, false); if (o.side != lastSide) switches++; lastSide = o.side; }
        check(switches == 0, "No chatter: target inside the hysteresis band of the far limit does not trigger an unwind");
    }

    static void modes() {
        TurretUnwindPlanner p = new TurretUnwindPlanner(new TurretUnwindPlanner.Config());
        TurretUnwindPlanner.Output o = p.update(30, 1, 0, Double.NaN, 0, 0, true, false, false, 1, 0.02);
        check(o.state == State.FAULT && !o.shotAllowed && Double.isNaN(o.commandDeg), "Modes: unknown turret angle -> FAULT, no command");
        o = p.update(30, 1, 0, 10, 0, 0, true, true, false, 1.02, 0.02);
        check(o.state == State.MANUAL && !o.shotAllowed, "Modes: manual passes through");
        o = p.update(Double.NaN, 1, 0, 10, 0, 0, false, false, false, 1.04, 0.02);
        check(Double.isNaN(o.commandDeg) && !o.shotAllowed, "Modes: no bearing -> hold in place");
        check(TurretUnwindPlanner.blocksShot(State.UNWINDING) && !TurretUnwindPlanner.blocksShot(State.TRACKING), "Modes: blocksShot table");
        boolean threw = false;
        try { TurretUnwindPlanner.Config bad = new TurretUnwindPlanner.Config(); bad.minDeg = -200; bad.maxDeg = 200; new TurretUnwindPlanner(bad); } catch (IllegalArgumentException e) { threw = true; }
        check(threw, "Modes: >= 360 deg interval refused");
    }

    static void feedforward() {
        org.firstinspires.ftc.teamcode.setup.TurretSystem.Request r = new org.firstinspires.ftc.teamcode.setup.TurretSystem.Request();
        r.yawRateDegPerSec = 90; r.localized = true;
        check(Math.abs(org.firstinspires.ftc.teamcode.setup.TurretSystem.targetRate(r, 0, 100) + 90) < 1e-9, "R08: chassis yaw is cancelled at once (turn left -> target moves right)");
        r.yawRateDegPerSec = 0; r.vLeftInPerSec = 20;
        double rate = org.firstinspires.ftc.teamcode.setup.TurretSystem.targetRate(r, 0, 100);
        check(Math.abs(rate - Math.toDegrees(-20.0 / 100)) < 1e-6, "R08: strafing left with the target ahead moves it right by v/r");
        r.vLeftInPerSec = 0; r.vForwardInPerSec = 30;
        check(Math.abs(org.firstinspires.ftc.teamcode.setup.TurretSystem.targetRate(r, 90, 60) - Math.toDegrees(30.0 / 60)) < 1e-6, "R08: driving forward past a target on the left swings it back (+)");
        r.localized = false;
        check(org.firstinspires.ftc.teamcode.setup.TurretSystem.targetRate(r, 90, 60) == 0, "R08: no localization -> yaw term only (conservative)");
    }

    static double TurretUnwindPlanner_wrap(double d) { return d - 360 * Math.round(d / 360); }
}
