package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.scoring.FireGate;
import org.firstinspires.ftc.teamcode.scoring.FlightTimeTable;
import org.firstinspires.ftc.teamcode.scoring.JointShotOptimizer;
import org.firstinspires.ftc.teamcode.scoring.ShotAttemptLog;
import org.firstinspires.ftc.teamcode.scoring.ShotTable;
import org.firstinspires.ftc.teamcode.scoring.VirtualTargetSolver;
import org.firstinspires.ftc.teamcode.setup.MatchSettings;
import org.firstinspires.ftc.teamcode.setup.TurretSystem;

/** Moving shots M1-M5: virtual target, flight-time table, turret feedforward, fire gate, attempt log. Desktop only. */
public final class ShootWhileMovingScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    private static boolean near(double a, double b, double tol) { return Math.abs(a - b) <= tol; }

    public static void main(String[] args) {
        flightTable();
        virtualTarget();
        landsOnTarget();
        optimizerOffIsUnchanged();
        optimizerOn();
        feedforward();
        gate();
        motion();
        attemptLog();
        defaults();
        System.out.println("SHOOT WHILE MOVING CHECKS PASSED (" + passed + ")");
    }

    // ---------------------------------------------------------------- M2
    static void flightTable() {
        FlightTimeTable t = new FlightTimeTable();
        check(Double.isNaN(t.flightSec(BallType.POLLEN, 60)), "empty table: no flight time");
        check(t.put(BallType.POLLEN, 48, 0.40) && t.put(BallType.POLLEN, 96, 0.60), "rows accepted");
        check(!t.put(BallType.POLLEN, 60, 5.0) && !t.put(BallType.POLLEN, 60, 0.0) && !t.put(BallType.POLLEN, 2, 0.4), "implausible rows refused");
        check(near(t.flightSec(BallType.POLLEN, 72), 0.50, 1e-9), "interpolates between rows");
        check(near(t.flightSec(BallType.POLLEN, 44), 0.40, 1e-9) && near(t.flightSec(BallType.POLLEN, 100), 0.60, 1e-9), "within the margin: end value");
        check(Double.isNaN(t.flightSec(BallType.POLLEN, 30)) && Double.isNaN(t.flightSec(BallType.POLLEN, 120)), "never extrapolates past the margin");
        check(Double.isNaN(t.flightSec(BallType.NECTAR, 72)), "NECTAR does not borrow POLLEN rows by default");
        check(t.put(BallType.POLLEN, 48.5, 0.42) && t.size(BallType.POLLEN) == 2 && near(t.flightSec(BallType.POLLEN, 48.5), 0.42, 1e-9), "same distance (within 1 in) replaces the row");
        FlightTimeTable r = FlightTimeTable.fromText(t.toText() + "garbage line\nNECTAR,60,abc\n");
        check(r.size() == 2 && near(r.flightSec(BallType.POLLEN, 72), t.flightSec(BallType.POLLEN, 72), 1e-3), "text round trip, bad lines skipped");
    }

    // ---------------------------------------------------------------- M1
    static VirtualTargetSolver.FlightTime constant(final double sec) {
        return new VirtualTargetSolver.FlightTime() { @Override public double sec(double d) { return sec; } };
    }

    static void virtualTarget() {
        VirtualTargetSolver.Config c = new VirtualTargetSolver.Config();
        VirtualTargetSolver.Result still = VirtualTargetSolver.solve(c, constant(0.5), 0, 0, 60, 1, 0, 0, 0, 0, 0, 0);
        check(still.ok && near(still.aimLeftDeg, 0, 1e-9) && near(still.effectiveIn, 60, 1e-9), "standing still: no lead, same distance");
        // Strafing LEFT at 20 in/s, target straight ahead at 60 in, 0.5 s in the air: the ball drifts 10 in left, aim right.
        VirtualTargetSolver.Result s = VirtualTargetSolver.solve(c, constant(0.5), 0, 0, 60, 1, 0, 20, 0, 0, 0, 0);
        check(s.ok && near(s.aimLeftDeg, -Math.toDegrees(Math.atan2(10, 60)), 0.01), "strafe left -> aim right by atan(10/60): " + s.describe());
        check(near(s.effectiveIn, Math.hypot(60, 10), 0.3), "strafe: slightly longer effective distance");
        // Driving TOWARD the HIVE at 20 in/s with flight = 0.3 + 0.004 d: eff = 60 - 20 (0.3 + 0.004 eff) -> 50 in.
        VirtualTargetSolver.FlightTime lin = new VirtualTargetSolver.FlightTime() { @Override public double sec(double d) { return 0.3 + 0.004 * d; } };
        VirtualTargetSolver.Result f = VirtualTargetSolver.solve(c, lin, 0, 0, 60, 1, 20, 0, 0, 0, 0, 0);
        check(f.ok && near(f.effectiveIn, 50, 0.3) && near(f.aimLeftDeg, 0, 1e-6) && f.iterations > 1, "toward the HIVE: iterated to a shorter shot: " + f.describe());
        // The target off to the left: the lead is measured from the TARGET bearing, not the turret.
        VirtualTargetSolver.Result side = VirtualTargetSolver.solve(c, constant(0.5), 40, 30, 60, 1, 0, 0, 0, 0, 0, 0);
        check(side.ok && near(side.aimLeftDeg, 0, 1e-9), "still robot, turret not yet on the target: still no lead");
        // Release delay counts as time the ball rides with the robot.
        c.releaseDelaySec = 0.1;
        VirtualTargetSolver.Result d = VirtualTargetSolver.solve(c, constant(0.5), 0, 0, 60, 1, 0, 20, 0, 0, 0, 0);
        check(near(d.totalSec, 0.6, 1e-9) && d.aimLeftDeg < s.aimLeftDeg, "release delay adds to the lead");
        c.releaseDelaySec = 0;
        // Spinning left with the pivot 6 in ahead of the centre: the pivot moves left -> aim right.
        VirtualTargetSolver.Result spin = VirtualTargetSolver.solve(c, constant(0.5), 0, 0, 60, 1, 0, 0, 90, -90, 6, 0);
        check(spin.ok && spin.aimLeftDeg < -1, "robot spin moves the pivot sideways: lead against it: " + spin.describe());
        // Refusals: no flight time, absurd lead, bad inputs.
        check(!VirtualTargetSolver.solve(c, constant(Double.NaN), 0, 0, 60, 1, 0, 20, 0, 0, 0, 0).ok, "no flight time: refused");
        VirtualTargetSolver.Result big = VirtualTargetSolver.solve(c, constant(1.5), 0, 0, 40, 1, 0, 40, 0, 0, 0, 0);
        check(!big.ok && big.why.contains("limit"), "lead above 15 deg: refused, never fired: " + big.why);
        check(!VirtualTargetSolver.solve(c, constant(0.5), Double.NaN, Double.NaN, 60, 1, 0, 0, 0, 0, 0, 0).ok, "no bearing: refused");
        check(!VirtualTargetSolver.solve(c, constant(0.5), 0, 0, 60, 1, Double.NaN, 0, 0, 0, 0, 0).ok, "no speed: refused");
        c.scale = 0;
        check(near(VirtualTargetSolver.solve(c, constant(0.5), 0, 0, 60, 1, 0, 20, 0, 0, 0, 0).aimLeftDeg, 0, 1e-9), "lead scale 0 = no compensation");
    }

    /** Physics check: fire along the solved aim at the speed that covers eff in the flight time, plus the robot's velocity. */
    static void landsOnTarget() {
        VirtualTargetSolver.Config c = new VirtualTargetSolver.Config();
        final double[][] cases = {{0, 60, 12, -9}, {25, 80, -10, 6}, {-30, 50, 8, 8}, {10, 100, 0, -14}};
        VirtualTargetSolver.FlightTime lin = new VirtualTargetSolver.FlightTime() { @Override public double sec(double d) { return 0.25 + 0.003 * d; } };
        for (double[] k : cases) {
            double bearing = k[0], dist = k[1], vF = k[2], vL = k[3];
            VirtualTargetSolver.Result r = VirtualTargetSolver.solve(c, lin, bearing, bearing, dist, 1, vF, vL, 0, 0, 0, 0);
            check(r.ok, "case solves: " + r.why);
            double aim = Math.toRadians(bearing + r.aimLeftDeg), t = r.totalSec, speed = r.effectiveIn / r.flightSec;
            double x = (speed * Math.cos(aim) + vF) * t, y = (speed * Math.sin(aim) + vL) * t;
            double tx = dist * Math.cos(Math.toRadians(bearing)), ty = dist * Math.sin(Math.toRadians(bearing));
            check(Math.hypot(x - tx, y - ty) < 0.6, String.format("ball lands within 0.6 in of the target (%.2f) for bearing %.0f, %.0f in, v (%.0f, %.0f)", Math.hypot(x - tx, y - ty), bearing, dist, vF, vL));
        }
    }

    // ---------------------------------------------------------------- optimizer integration
    static ShotTable table() {
        ShotTable t = new ShotTable();
        t.put(BallType.POLLEN, 48, 3000, 0.40);
        t.put(BallType.POLLEN, 96, 3600, 0.55);
        return t;
    }

    static JointShotOptimizer.Request req(double range, double vF, double vL, double yaw) {
        JointShotOptimizer.Request q = new JointShotOptimizer.Request();
        q.type = BallType.POLLEN; q.rangeIn = range; q.turretDeg = 0; q.targetBearingDeg = 0; q.currentRpm = 3000; q.currentHood = 0.4;
        q.vForward = vF; q.vLeft = vL; q.yawRateDegPerSec = yaw;
        return q;
    }

    static String sig(JointShotOptimizer.Plan p) {
        return p.allowed + "|" + p.why + "|" + p.rpm + "|" + p.hood + "|" + p.aimLeftDeg + "|" + p.effectiveRangeIn + "|" + p.moving;
    }

    static void optimizerOffIsUnchanged() {
        double[][] motions = {{0, 0, 0}, {2, 0, 0}, {0, 2.5, 4}, {0, 10, 0}, {12, 0, 0}, {5, 5, 0}, {0, 0, 30}};
        for (double[] m : motions) {
            JointShotOptimizer before = new JointShotOptimizer(new JointShotOptimizer.Config(), table(), null);
            JointShotOptimizer.Config cOff = new JointShotOptimizer.Config();
            cOff.flights.put(BallType.POLLEN, 48, 0.4); cOff.flights.put(BallType.POLLEN, 96, 0.6);   // a table alone changes nothing while OFF
            JointShotOptimizer off = new JointShotOptimizer(cOff, table(), null);
            JointShotOptimizer.Request q = req(72, m[0], m[1], m[2]);
            check(sig(before.plan(q)).equals(sig(off.plan(q))), "moving shots OFF: identical plan to Phase 3 for motion " + m[0] + "," + m[1] + "," + m[2]);
        }
        // ON but standing still or drifting slowly: still the Phase 3 answer.
        for (double[] m : new double[][]{{0, 0, 0}, {2, 0, 0}, {0, 2.5, 4}}) {
            JointShotOptimizer.Config cOn = new JointShotOptimizer.Config();
            cOn.virtualTarget = true;
            JointShotOptimizer on = new JointShotOptimizer(cOn, table(), null);
            JointShotOptimizer before = new JointShotOptimizer(new JointShotOptimizer.Config(), table(), null);
            JointShotOptimizer.Request q = req(72, m[0], m[1], m[2]);
            check(sig(before.plan(q)).equals(sig(on.plan(q))), "moving shots ON, still/slow drift: identical plan for " + m[0] + "," + m[1] + "," + m[2]);
        }
    }

    static void optimizerOn() {
        JointShotOptimizer.Config c = new JointShotOptimizer.Config();
        c.virtualTarget = true;
        JointShotOptimizer o = new JointShotOptimizer(c, table(), null);
        JointShotOptimizer.Plan none = o.plan(req(72, 0, 10, 0));
        check(!none.allowed && none.why.contains("Setup 9") && none.aimLeftDeg == 0, "ON without flight times: refused, points to Setup 9: " + none.why);
        c.flights.put(BallType.POLLEN, 48, 0.40);
        c.flights.put(BallType.POLLEN, 96, 0.60);
        c.maxMissIn = 10;
        JointShotOptimizer.Plan p = o.plan(req(72, 0, 10, 0));
        double expect = -Math.toDegrees(Math.atan2(10 * 0.5, 72));
        check(p.allowed && p.moving && near(p.aimLeftDeg, expect, 0.3) && near(p.flightSec, 0.5, 0.01), "ON strafing left 10 in/s: aim right by the drift: " + p.describe());
        check(Double.isFinite(p.rpm) && p.effectiveRangeIn > 72, "rpm/hood picked for the (longer) effective distance");
        JointShotOptimizer.Plan toward = o.plan(req(72, 10, 0, 0));
        check(toward.allowed && toward.effectiveRangeIn < 72 && toward.rpm < p.rpm, "driving toward: shorter effective distance, lower rpm");
        JointShotOptimizer.Plan diag = o.plan(req(72, 6, 6, 0));
        check(!diag.allowed && diag.why.contains("combined"), "diagonal blocked until validated: " + diag.why);
        c.combinedValidated = true;
        check(o.plan(req(72, 6, 6, 0)).allowed, "diagonal allowed once validated");
        JointShotOptimizer.Plan fast = o.plan(req(72, 0, 20, 0));
        check(!fast.allowed && fast.why.contains("validated"), "faster than the validated speed: refused: " + fast.why);
        JointShotOptimizer.Plan far = o.plan(req(120, 0, 10, 0));
        check(!far.allowed, "outside the flight table / shot map: refused: " + far.why);
        c.maxMissIn = 0.5;
        JointShotOptimizer.Plan risky = o.plan(req(72, 0, 10, 0));
        check(!risky.allowed && risky.why.contains("uncertain"), "conservative miss check still applies: " + risky.why);
    }

    // ---------------------------------------------------------------- M3: turret feedforward (Phase 3 R08, checked here)
    static void feedforward() {
        TurretSystem.Request r = new TurretSystem.Request();
        r.yawRateDegPerSec = 30;
        check(near(TurretSystem.targetRate(r, 0, 60), -30, 1e-9), "robot turning LEFT 30 deg/s: turret fed 30 deg/s RIGHT");
        r.yawRateDegPerSec = 0; r.localized = true; r.vLeftInPerSec = 10; r.vForwardInPerSec = 0;
        check(near(TurretSystem.targetRate(r, 0, 60), -Math.toDegrees(10.0 / 60), 1e-6), "strafing left past a HIVE ahead: bearing moves right (parallax)");
        r.localized = false;
        check(near(TurretSystem.targetRate(r, 0, 60), 0, 1e-9), "no localization: yaw term only");
    }

    // ---------------------------------------------------------------- M4
    static FireGate.Input in(boolean manual, boolean moving) {
        FireGate.Input i = new FireGate.Input();
        i.manual = manual; i.moving = moving; i.localized = true; i.cameraTarget = true; i.targetAgeSec = 0.05;
        i.targetBearingDeg = 10; i.predictedBearingDeg = 12; i.turretDeg = 10;
        return i;
    }

    static void gate() {
        FireGate.Config c = new FireGate.Config();
        FireGate g = new FireGate(c);
        FireGate.Input still = in(false, false);
        still.accelInPerSec2 = 500; still.cameraTarget = false; still.localized = false;
        check(g.check(still).ok, "stationary automatic shot: nothing extra (unchanged)");
        FireGate.Input mv = in(false, true);
        mv.accelInPerSec2 = 500;
        check(g.check(mv).ok, "moving shots OFF: the moving checks are not used");
        c.movingShots = true;
        check(!g.check(mv).ok && g.check(mv).why.contains("steady"), "ON: braking hard blocks the feed");
        mv.accelInPerSec2 = 10;
        check(g.check(mv).ok, "ON: steady speed, fresh camera, agreeing odometry: ok");
        mv.yawAccelDegPerSec2 = 400;
        check(!g.check(mv).ok, "ON: turn rate changing fast blocks");
        mv.yawAccelDegPerSec2 = 0;
        mv.cameraTarget = false;
        check(!g.check(mv).ok, "ON: memory-only target blocks a moving shot");
        mv.cameraTarget = true; mv.targetAgeSec = 0.5;
        check(!g.check(mv).ok, "ON: stale sighting blocks");
        mv.targetAgeSec = 0.05; mv.localized = false;
        check(!g.check(mv).ok, "ON: no Pinpoint blocks");
        mv.localized = true; mv.predictedBearingDeg = 60;
        check(!g.check(mv).ok && g.check(mv).why.contains("disagree"), "ON: camera vs odometry 50 deg apart (flipped sign?) blocks");
        mv.predictedBearingDeg = Double.NaN;
        check(g.check(mv).ok, "ON: no odometry prediction: that check is skipped");
        c.movingShots = false;
        // Manual wrong-way guard (always on unless set to 0).
        FireGate.Input m = in(true, false);
        m.turretDeg = 150;
        FireGate.Output o = g.check(m);
        check(!o.ok && o.wrongWay && o.why.contains("140"), "manual shot with the turret 140 deg off our HIVE: refused: " + o.why);
        m.turretDeg = -170; m.targetBearingDeg = 175;
        check(g.check(m).ok, "angles wrap: -170 vs 175 is 15 deg apart, ok");
        m.turretDeg = 35; m.targetBearingDeg = 10;
        check(g.check(m).ok, "manual shot 25 deg off: allowed (driver's call)");
        m.turretDeg = 90; m.cameraTarget = false;
        check(g.check(m).ok, "manual shot with no camera view (vision down): allowed as before");
        m.cameraTarget = true; m.targetAgeSec = 1.0;
        check(g.check(m).ok, "old sighting does not block a manual shot");
        m.targetAgeSec = 0.05; m.turretDeg = Double.NaN;
        check(g.check(m).ok, "unknown turret angle: no wrong-way verdict");
        m.turretDeg = 150; c.manualWrongWayDeg = 0;
        check(g.check(m).ok, "guard set to 0 = off");
    }

    static void motion() {
        FireGate.Motion mo = new FireGate.Motion();
        // Driving straight across the field at 20 in/s while spinning: robot-frame velocity rotates, field velocity does not.
        for (int i = 0; i <= 100; i++) {
            double t = i * 0.02, h = 90 * t, hr = Math.toRadians(h);
            mo.update(t, 20 * Math.cos(-hr), 20 * Math.sin(-hr), h, 90);
        }
        check(mo.accel() < 2 && near(mo.speed(), 20, 1e-6), "spinning while translating steadily: no acceleration (" + mo.accel() + ")");
        FireGate.Motion br = new FireGate.Motion();
        for (int i = 0; i <= 25; i++) br.update(i * 0.02, 30 - 60 * i * 0.02, 0, 0, 0);
        check(near(br.accel(), 60, 6), "braking 30 -> 0 in/s in 0.5 s: about 60 in/s2 (" + br.accel() + ")");
        FireGate.Motion gap = new FireGate.Motion();
        gap.update(0, 0, 0, 0, 0);
        gap.update(1.0, 30, 0, 0, 0);
        check(gap.accel() == 0, "a long loop gap does not make a fake spike");
    }

    // ---------------------------------------------------------------- M5
    static void attemptLog() {
        ShotAttemptLog log = new ShotAttemptLog(5, 0.1);
        check(!log.due(0, false, false) && log.due(0, true, false) && log.due(0, false, true), "rows only while trying, or on a release");
        ShotAttemptLog.Row r = new ShotAttemptLog.Row();
        r.timeSec = 0; r.mode = "AUTO"; r.gateWhy = "a,b"; r.fired = false;
        log.add(r);
        check(!log.due(0.05, true, false) && log.due(0.11, true, false), "about 10 rows a second");
        for (int i = 0; i < 10; i++) { ShotAttemptLog.Row x = new ShotAttemptLog.Row(); x.timeSec = i; log.add(x); }
        check(log.size() == 5 && log.dropped() == 6, "bounded: non-fired rows stop at the cap");
        ShotAttemptLog.Row f = new ShotAttemptLog.Row(); f.timeSec = 20; f.fired = true;
        log.add(f);
        log.outcome(21, "made");
        check(log.size() == 7, "released balls and calls are still kept past the cap");
        String[] lines = log.toCsv().split("\n");
        int cols = ShotAttemptLog.HEADER.split(",").length;
        boolean same = true;
        for (String l : lines) same &= l.split(",", -1).length == cols;
        check(same, "every line has the header's " + cols + " columns (commas in reasons escaped)");
        check(lines[lines.length - 1].startsWith("21.00,CALL") && lines[lines.length - 1].endsWith("made"), "driver 2's call is its own CALL row");
        check(log.flushDue(30, 5), "changed: a save is due");
        log.flushed(30);
        check(!log.flushDue(31, 5), "just saved: not due");
    }

    static void defaults() {
        MatchSettings s = new MatchSettings();
        check(!s.movingShots && !s.movingCombinedOk && s.manualWrongWayDeg == 30 && s.maxShotAccelInPerSec2 == 30, "defaults: moving shots OFF, guard 30 deg");
        check(!new JointShotOptimizer.Config().virtualTarget && !new FireGate.Config().movingShots, "optimizer and gate default OFF");
    }
}
