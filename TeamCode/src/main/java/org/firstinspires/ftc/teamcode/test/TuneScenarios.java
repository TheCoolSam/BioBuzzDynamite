package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.scoring.FlightPhysics;
import org.firstinspires.ftc.teamcode.scoring.FlightTimeTable;
import org.firstinspires.ftc.teamcode.scoring.LauncherSetup;
import org.firstinspires.ftc.teamcode.scoring.LeadLearner;
import org.firstinspires.ftc.teamcode.scoring.ShotTable;
import org.firstinspires.ftc.teamcode.scoring.TouchpadCall;
import org.firstinspires.ftc.teamcode.setup.TuneProgress;
import org.firstinspires.ftc.teamcode.turret.TurretLimitFinder;

import java.util.List;
import java.util.Random;

/** Tune: Everything: touchpad calls, the turret limit finder, flight times from physics, the lead learner, progress. */
public final class TuneScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    public static void main(String[] args) {
        // These checks cover the turret logic at its full range; the battery cap has its own suite (TurretCapScenarios).
        org.firstinspires.ftc.teamcode.turret.TurretCap.set(org.firstinspires.ftc.teamcode.turret.TurretCap.MAX_DEG);
        touchpad();
        limits();
        physics();
        lead();
        progress();
        System.out.println("TUNE CHECKS PASSED (" + passed + ")");
    }

    // ---------------------------------------------------------------- touchpad

    /** One finger from (x0,y0) to (x1,y1) over sec, then lifted. Returns the call (or null). */
    static TouchpadCall.Call swipe(TouchpadCall t, double start, double x0, double y0, double x1, double y1, double sec) {
        TouchpadCall.Call out = null;
        int n = Math.max(2, (int) Math.round(sec / 0.02));
        for (int i = 0; i <= n; i++) {
            double u = i / (double) n;
            TouchpadCall.Call c = t.update(start + u * sec, true, x0 + u * (x1 - x0), y0 + u * (y1 - y0), false);
            if (c != null) out = c;
        }
        TouchpadCall.Call c = t.update(start + sec + 0.02, false, 0, 0, false);
        return c != null ? c : out;
    }

    static void touchpad() {
        TouchpadCall t = new TouchpadCall(new TouchpadCall.Config());
        // A resting finger never makes a call, however long.
        TouchpadCall.Call any = null;
        for (int i = 0; i < 300; i++) { TouchpadCall.Call c = t.update(i * 0.02, true, 0.1 + 0.01 * Math.sin(i), -0.2, false); if (c != null) any = c; }
        check(any == null, "resting finger: no call");
        check(t.update(6.1, false, 0, 0, false) == null, "lifting a resting finger: no call");
        // Click = MADE (only the click, not the touch).
        TouchpadCall.Call c = null;
        double now = 10;
        for (int i = 0; i < 10; i++) { TouchpadCall.Call x = t.update(now + i * 0.02, true, 0, 0, i >= 3 && i <= 6); if (x != null) c = x; }
        check(c != null && c.made(), "click = MADE");
        check(t.update(now + 0.3, false, 0, 0, false) == null, "lifting after a click: nothing more");
        // Swipes (default signs: up = +y, right = +x).
        check(swipe(t, 20, 0, -0.6, 0, 0.6, 0.25).kind == TouchpadCall.Kind.LONG, "swipe up = LONG");
        check(swipe(t, 21, 0, 0.6, 0, -0.6, 0.25).kind == TouchpadCall.Kind.SHORT, "swipe down = SHORT");
        check(swipe(t, 22, 0.6, 0, -0.6, 0, 0.25).kind == TouchpadCall.Kind.LEFT, "swipe left = LEFT");
        check(swipe(t, 23, -0.6, 0, 0.6, 0, 0.25).kind == TouchpadCall.Kind.RIGHT, "swipe right = RIGHT");
        check(swipe(t, 24, 0, 0, 0, 0.5, 0.2).size == TouchpadCall.Size.SMALL, "short swipe = a little");
        check(swipe(t, 25, 0, -0.7, 0, 0.7, 0.2).size == TouchpadCall.Size.BIG, "long swipe = a lot");
        check(swipe(t, 26, 0, 0, 0.1, 0.2, 0.2) == null, "tiny movement: no call");
        check(swipe(t, 27, 0, -0.6, 0, 0.6, 2.0) == null && t.lastIgnored().contains("slow"), "slow drag ignored, told why");
        check(swipe(t, 30, -0.5, -0.5, 0.5, 0.5, 0.25) == null && t.lastIgnored().contains("diagonal"), "diagonal ignored, told why");
        check(swipe(t, 31, 0, -0.6, 0, 0.6, 0.25) != null && t.lastIgnored().isEmpty(), "a good swipe clears the message");
        // Two calls too close together: the second is dropped (a bounce).
        check(swipe(t, 40, 0, -0.6, 0, 0.6, 0.1) != null, "first quick swipe counts");
        check(swipe(t, 40.15, 0, -0.6, 0, 0.6, 0.1) == null, "a swipe 0.1 s later is a bounce");
        // Clicked while moving: MADE only, the movement is not a swipe.
        TouchpadCall.Call made = null, after = null;
        for (int i = 0; i <= 10; i++) { TouchpadCall.Call x = t.update(50 + i * 0.02, true, 0, -0.6 + 0.12 * i, i == 5); if (x != null) made = x; }
        after = t.update(50.3, false, 0, 0, false);
        check(made != null && made.made() && after == null, "click during a slide = MADE only");
        // Two fingers (the finish gesture) never make a call.
        TouchpadCall.Call two = null;
        for (int i = 0; i <= 10; i++) { TouchpadCall.Call x = t.update(60 + i * 0.02, true, 0, -0.6 + 0.12 * i, false, i > 2); if (x != null) two = x; }
        check(t.update(60.3, false, 0, 0, false, false) == null && two == null, "two fingers: no call");
        // The SDK y the other way round: the sign check fixes it.
        TouchpadCall.Config flipped = new TouchpadCall.Config();
        check(TouchpadCall.learnSigns(flipped, true, 0.02, -1.0), "sign check: up swipe read");
        check(flipped.ySign == -1, "sign check: y flipped");
        check(!TouchpadCall.learnSigns(flipped, false, 0.1, 0.9), "sign check: an up swipe is not a right swipe");
        check(TouchpadCall.learnSigns(flipped, false, 0.9, 0.05) && flipped.xSign == 1, "sign check: right is +x");
        TouchpadCall f = new TouchpadCall(flipped);
        check(swipe(f, 70, 0, 0.6, 0, -0.6, 0.25).kind == TouchpadCall.Kind.LONG, "flipped pad: finger moving to -y is up = LONG");
    }

    // ---------------------------------------------------------------- turret limits

    /** Turret on blocks: speed follows power above friction; a hard stop (or none) somewhere. */
    static final class Turret {
        double angle, friction = 0.06, degPerSecPerPower = 120, stopLeft = 1e9, stopRight = -1e9;
        void step(double power, double dt) {
            double p = Math.abs(power) > friction ? power - Math.signum(power) * friction : 0;
            angle += p * degPerSecPerPower * dt;
            angle = Math.max(stopRight, Math.min(stopLeft, angle));
        }
    }

    static double run(TurretLimitFinder f, Turret t, double secs, boolean held) {
        double now = 0, maxPower = 0;
        for (int i = 0; i < secs / 0.02 && (f.running() || i == 0); i++) {
            now += 0.02;
            double p = f.update(now, t.angle, held);
            maxPower = Math.max(maxPower, Math.abs(p));
            t.step(p, 0.02);
        }
        return maxPower;
    }

    static void limits() {
        // A hard stop at +104 deg: found, saved just inside, backed off, never pushed past the max power.
        Turret t = new Turret(); t.stopLeft = 104;
        TurretLimitFinder f = new TurretLimitFinder(new TurretLimitFinder.Config());
        f.start(1, 0, 0.06, 0);
        double maxP = run(f, t, 60, true);
        check(f.state() == TurretLimitFinder.State.FOUND, "hard stop found: " + f.describe());
        check(Math.abs(f.end() - 102.5) < 1.0, "end saved 1.5 deg inside the stop: " + f.end());
        check(t.angle < 104 - 2, "backed off the stop: " + t.angle);
        check(maxP <= 0.35 + 1e-9, "power never above the creep maximum");
        // Creep speed: roughly the 12 deg/s asked.
        Turret s = new Turret(); s.stopLeft = 200;
        TurretLimitFinder g = new TurretLimitFinder(new TurretLimitFinder.Config());
        g.start(1, 0, 0.06, 0);
        double now = 0;
        for (int i = 0; i < 150; i++) { now += 0.02; s.step(g.update(now, s.angle, true), 0.02); }
        check(g.speedDegPerSec() > 6 && g.speedDegPerSec() < 20, "creeps at about 12 deg/s: " + g.speedDegPerSec());
        // No stop at all: stops at the 130 deg cap, never toward the rear.
        run(g, s, 60, true);
        check(g.state() == TurretLimitFinder.State.CAPPED && Math.abs(g.end() - 130) < 1e-9, "no stop: capped at 130");
        check(s.angle < 132, "never past the cap: " + s.angle);
        // Right side, a cable that goes tight at -97.
        Turret r = new Turret(); r.stopRight = -97;
        TurretLimitFinder h = new TurretLimitFinder(new TurretLimitFinder.Config());
        h.start(-1, 0, 0.06, 0);
        run(h, r, 60, true);
        check(h.state() == TurretLimitFinder.State.FOUND && Math.abs(h.end() + 95.5) < 1.0, "right end found: " + h.end());
        // Letting go: zero power at once, and nothing found.
        Turret q = new Turret(); q.stopLeft = 80;
        TurretLimitFinder k = new TurretLimitFinder(new TurretLimitFinder.Config());
        k.start(1, 0, 0.06, 0);
        now = 0;
        for (int i = 0; i < 100; i++) { now += 0.02; q.step(k.update(now, q.angle, true), 0.02); }
        double at = q.angle;
        double p = k.update(now + 0.02, q.angle, false);
        check(p == 0 && k.running() && !Double.isFinite(k.end()), "let go: power off, still waiting");
        for (int i = 0; i < 100; i++) { now += 0.02; q.step(k.update(now, q.angle, false), 0.02); }
        check(Math.abs(q.angle - at) < 1e-9 && k.running(), "let go for 2 s: did not move, not 'found'");
        for (int i = 0; i < 1500 && k.running(); i++) { now += 0.02; q.step(k.update(now, q.angle, true), 0.02); }
        check(k.state() == TurretLimitFinder.State.FOUND && Math.abs(k.end() - 78.5) < 1.0, "held again: carries on to the stop " + k.end());
        // Starting against the stop (or a dead servo): NOT_MOVING, nothing saved.
        Turret d = new Turret(); d.stopLeft = 1;
        d.angle = 1;
        TurretLimitFinder m = new TurretLimitFinder(new TurretLimitFinder.Config());
        m.start(1, 1, 0.06, 0);
        run(m, d, 60, true);
        check(m.state() == TurretLimitFinder.State.NOT_MOVING && !Double.isFinite(m.end()), "did not move: not moving, nothing to save");
        // A sticky start (high friction) still finds the far stop, not the start.
        Turret st = new Turret(); st.friction = 0.2; st.stopLeft = 60;
        TurretLimitFinder n = new TurretLimitFinder(new TurretLimitFinder.Config());
        n.start(1, 0, 0.06, 0);
        run(n, st, 120, true);
        check(n.state() == TurretLimitFinder.State.FOUND && Math.abs(n.end() - 58.5) < 1.5, "sticky turret: far stop found " + n.end());
        // Angle lost mid-way: stops.
        TurretLimitFinder lost = new TurretLimitFinder(new TurretLimitFinder.Config());
        lost.start(1, 0, 0.06, 0);
        check(lost.update(0.02, Double.NaN, true) == 0 && !lost.running(), "angle lost: stop");
    }

    // ---------------------------------------------------------------- physics

    static void physics() {
        // Kinematics: 72 in at 45 deg, 24.1 in up: sqrt(2 (72 - 24.1) / 386.09) = 0.498 s.
        double t = FlightPhysics.kinematicSec(72, Math.toRadians(45), 24.1);
        check(Math.abs(t - 0.498) < 0.002, "kinematic flight time " + t);
        // Check it really passes the opening: speed from range, height at that time.
        double v = 72 / (Math.cos(Math.toRadians(45)) * t);
        double y = v * Math.sin(Math.toRadians(45)) * t - 0.5 * FlightPhysics.G_IN_PER_S2 * t * t;
        check(Math.abs(y - 24.1) < 0.01, "the ball is at the opening height then: " + y);
        check(Double.isNaN(FlightPhysics.kinematicSec(20, Math.toRadians(30), 24.1)), "too flat to reach the opening: NaN");
        check(FlightPhysics.kinematicSec(120, Math.toRadians(40), 24.1) > FlightPhysics.kinematicSec(60, Math.toRadians(40), 24.1), "further = longer");
        LauncherSetup ls = new LauncherSetup(0.2, 0.8, 0.1, 0.9);
        FlightPhysics.Estimate e = FlightPhysics.estimate(ls, 72, 3000, 0.5);
        check(e.how.equals("angle") && Math.abs(e.launchDeg - 42.5) < 0.01, "hood 0.5 -> 42.5 deg launch, angle method");
        check(e.sec > 0.3 && e.sec < 0.8, "plausible flight time " + e.sec);
        FlightPhysics.Estimate w = FlightPhysics.estimate(null, 72, 3000, 0.5);
        check(w.how.startsWith("wheel") && Double.isFinite(w.sec), "no hood stops: wheel estimate");
        // Fill: every 6 in over the tuned range, both ends, ordered.
        ShotTable shots = new ShotTable();
        shots.put(BallType.POLLEN, 40, 2600, 0.35);
        shots.put(BallType.POLLEN, 70, 3000, 0.5);
        shots.put(BallType.POLLEN, 100, 3500, 0.6);
        FlightTimeTable ft = new FlightTimeTable();
        List<FlightPhysics.Estimate> rows = FlightPhysics.fill(shots, BallType.POLLEN, ft, ls, false);
        check(rows.size() == 11, "40..100 every 6 in = 11 rows: " + rows.size());
        check(ft.size(BallType.POLLEN) == 11 && ft.size(BallType.NECTAR) == 0, "only pollen filled");
        boolean rising = true;
        for (int i = 1; i < rows.size(); i++) if (rows.get(i).sec <= rows.get(i - 1).sec) rising = false;
        check(rising, "flight time grows with distance");
        check(Double.isFinite(ft.flightSec(BallType.POLLEN, 85)), "the moving-shot lookup now has a value at 85 in");
        // A row from somewhere else stays unless replace.
        FlightTimeTable kept = new FlightTimeTable();
        kept.put(BallType.POLLEN, 70, 0.9);
        FlightPhysics.fill(shots, BallType.POLLEN, kept, ls, false);
        check(Math.abs(kept.flightSec(BallType.POLLEN, 70) - 0.9) < 1e-9, "existing row kept");
        FlightPhysics.fill(shots, BallType.POLLEN, kept, ls, true);
        check(kept.flightSec(BallType.POLLEN, 70) < 0.9, "replace: physics everywhere");
        check(FlightPhysics.fill(new ShotTable(), BallType.POLLEN, new FlightTimeTable(), ls, false).isEmpty(), "no shot table: nothing");
    }

    // ---------------------------------------------------------------- lead

    /**
     * Simulated driving pass: the ball misses by (needed lead - used lead) along the motion. The true lead is
     * {@code truth}; the driver calls the miss direction, plus some made shots near the right value.
     */
    static LeadLearner learn(double truth, double start, int shots, long seed) {
        LeadLearner l = new LeadLearner(new LeadLearner.Config(), start);
        Random r = new Random(seed);
        for (int i = 0; i < shots; i++) {
            double speed = 6 + 4 * (i % 4);
            boolean strafe = i % 2 == 0;
            double turret = r.nextDouble() * 40 - 20;
            double a = Math.toRadians(turret);
            // Strafing: velocity across the shot line; driving: along it (toward or away).
            double across = strafe ? speed * (r.nextBoolean() ? 1 : -1) : 0, toward = strafe ? 0 : speed * (r.nextBoolean() ? 1 : -1);
            double vF = toward * Math.cos(a) - across * Math.sin(a), vL = toward * Math.sin(a) + across * Math.cos(a);
            LeadLearner.Shot s = new LeadLearner.Shot(vF, vL, turret);
            double flight = 0.5;
            double miss = (truth - l.scale()) * flight * speed;   // inches, in the direction of motion
            TouchpadCall.Call call;
            if (Math.abs(miss) < 1) call = new TouchpadCall.Call(TouchpadCall.Kind.MADE, TouchpadCall.Size.NONE, 0);
            else {
                double sign = Math.signum(miss) * Math.signum(strafe ? across : toward);
                TouchpadCall.Kind k = strafe ? (sign > 0 ? TouchpadCall.Kind.LEFT : TouchpadCall.Kind.RIGHT) : (sign > 0 ? TouchpadCall.Kind.LONG : TouchpadCall.Kind.SHORT);
                call = new TouchpadCall.Call(k, Math.abs(miss) > 6 ? TouchpadCall.Size.BIG : TouchpadCall.Size.SMALL, 1);
            }
            l.record(s, call);
        }
        return l;
    }

    static void lead() {
        LeadLearner.Shot s = new LeadLearner.Shot(10, 0, 0);
        check(Math.abs(s.toward() - 10) < 1e-9 && Math.abs(s.across()) < 1e-9, "driving straight at it: all toward");
        LeadLearner.Shot side = new LeadLearner.Shot(10, 0, 90);
        check(Math.abs(side.across() + 10) < 1e-9, "turret 90 left, driving forward: moving to the shot's right");
        for (double truth : new double[]{0.7, 1.0, 1.3, 1.6}) {
            LeadLearner l = learn(truth, 1.0, 16, 7);
            check(Math.abs(l.scale() - truth) < 0.15, "learns lead " + truth + " from 1.0: " + l.scale());
        }
        LeadLearner far = learn(1.8, 0.9, 20, 3);
        check(Math.abs(far.scale() - 1.8) < 0.2, "learns a lead far from the start: " + far.scale());
        // Direction checks one by one.
        LeadLearner one = new LeadLearner(new LeadLearner.Config(), 1.0);
        one.record(new LeadLearner.Shot(10, 0, 0), new TouchpadCall.Call(TouchpadCall.Kind.LONG, TouchpadCall.Size.BIG, 1));
        check(one.scale() > 1.0, "driving at the HIVE and LONG: more lead");
        LeadLearner two = new LeadLearner(new LeadLearner.Config(), 1.0);
        two.record(new LeadLearner.Shot(0, 10, 0), new TouchpadCall.Call(TouchpadCall.Kind.RIGHT, TouchpadCall.Size.BIG, 1));
        check(two.scale() < 1.0, "sliding left and missed RIGHT: less lead");
        LeadLearner three = new LeadLearner(new LeadLearner.Config(), 1.0);
        three.record(new LeadLearner.Shot(0, 10, 0), new TouchpadCall.Call(TouchpadCall.Kind.LONG, TouchpadCall.Size.BIG, 1));
        check(three.scale() == 1.0 && three.motionCalls() == 0, "LONG while sliding sideways: not the lead, unchanged");
        LeadLearner still = new LeadLearner(new LeadLearner.Config(), 1.0);
        still.record(new LeadLearner.Shot(0.5, 0.5, 0), new TouchpadCall.Call(TouchpadCall.Kind.SHORT, TouchpadCall.Size.BIG, 1));
        check(still.scale() == 1.0, "robot still: a miss is the shot map's job");
        LeadLearner small = new LeadLearner(new LeadLearner.Config(), 1.0);
        small.record(new LeadLearner.Shot(10, 0, 0), new TouchpadCall.Call(TouchpadCall.Kind.LONG, TouchpadCall.Size.SMALL, 1));
        check(Math.abs(small.scale() - 1.125) < 1e-9, "a little = half a step");
        LeadLearner made = new LeadLearner(new LeadLearner.Config(), 1.2);
        for (int i = 0; i < 6; i++) made.record(new LeadLearner.Shot(8 + i, 0, 0), new TouchpadCall.Call(TouchpadCall.Kind.MADE, TouchpadCall.Size.NONE, 0));
        check(made.scale() == 1.2 && made.settled(), "six made in a row: settled, unchanged");
        check(made.fastestGood(4, 0.75) == 13, "nobody drove under 8 in/s: still 13 in/s is proven good");
        LeadLearner clamp = new LeadLearner(new LeadLearner.Config(), 1.0);
        for (int i = 0; i < 40; i++) clamp.record(new LeadLearner.Shot(15, 0, 0), new TouchpadCall.Call(TouchpadCall.Kind.LONG, TouchpadCall.Size.BIG, 1));
        check(clamp.scale() <= 2.5, "never past the maximum lead");
        // Hit rate by speed: 4 of 4 at 6 in/s, 1 of 4 at 15 in/s -> good up to 8 in/s only.
        LeadLearner b = new LeadLearner(new LeadLearner.Config(), 1.0);
        for (int i = 0; i < 4; i++) b.record(new LeadLearner.Shot(6, 0, 0), new TouchpadCall.Call(TouchpadCall.Kind.MADE, TouchpadCall.Size.NONE, 0));
        for (int i = 0; i < 4; i++) b.record(new LeadLearner.Shot(15, 0, 0), i == 0 ? new TouchpadCall.Call(TouchpadCall.Kind.MADE, TouchpadCall.Size.NONE, 0)
                : new TouchpadCall.Call(TouchpadCall.Kind.LEFT, TouchpadCall.Size.SMALL, 1));
        check(b.fastestGood(4, 0.75) == 8, "fastest good speed 8 in/s: " + b.fastestGood(4, 0.75));
        check(b.bands().contains("4/4"), "bands shown");
    }

    // ---------------------------------------------------------------- progress

    static void progress() {
        TuneProgress p = new TuneProgress();
        p.padYSign = -1; p.padChecked = true;
        p.markDone("pidf", "P 1.2 F 14");
        p.markSkipped("sysid");
        TuneProgress q = TuneProgress.fromText(p.toText());
        check(q.padYSign == -1 && q.padXSign == 1 && q.padChecked, "touchpad signs kept");
        check(q.done("pidf") && q.skipped("sysid") && !q.done("sysid"), "done and skipped kept");
        check(q.note("pidf").equals("P 1.2 F 14"), "note kept");
        q.markSkipped("pidf");
        check(q.done("pidf"), "skipping never undoes a done step");
        String[] ids = {"a", "b", "c", "d"};
        TuneProgress r = new TuneProgress();
        r.markDone("a", null);
        boolean[] ok = {false, true, false, false};
        check(TuneProgress.next(0, ids, ok, new boolean[4], r) == 2, "skips done and already-saved steps");
        check(TuneProgress.next(0, ids, ok, new boolean[]{false, true, false, false}, r) == 1, "a redo is run even if saved");
        r.markDone("c", null); r.markDone("d", null);
        check(TuneProgress.next(0, ids, ok, new boolean[4], r) == -1, "all done");
        r.forget("d");
        check(TuneProgress.next(3, ids, ok, new boolean[4], r) == 3, "forgotten step is to do again");
        check(TuneProgress.fromText("garbage\nstep.x=maybe\npadYSign=zz").padYSign == 1, "bad lines ignored");
        check(TuneProgress.fromText(null).describe("x").equals("to do"), "no file: all to do");
    }
}
