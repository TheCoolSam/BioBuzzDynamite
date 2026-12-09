package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.match.BallCountHandoff;
import org.firstinspires.ftc.teamcode.scoring.BallInventory;
import org.firstinspires.ftc.teamcode.scoring.BallRetention;
import org.firstinspires.ftc.teamcode.scoring.IntakeCountCheck;
import org.firstinspires.ftc.teamcode.scoring.IntakeDipCounter;
import org.firstinspires.ftc.teamcode.scoring.IntakeDipTuner;

import java.util.Random;

/** Setup 7b: ball counting from the intake speed dip, its colour-sensor cross-check, the 4-ball limit and the slow hold. */
public final class BallCounterScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    public static void main(String[] args) {
        defaults();
        counting();
        rejects();
        tuning();
        twoShafts();
        inventory();
        crossCheck();
        retention();
        handoff();
        System.out.println("BALL COUNTER CHECKS PASSED (" + passed + ")");
    }

    /** A simulated roller: free speed with wobble, a dip of {@code depth} for {@code dipSec} at each ball time. */
    static final class Roller {
        final Random r;
        final double free, wobble;
        double[] ballAt = new double[0], depths = null;
        double depth = 0.3, dipSec = 0.12, spinUp = 0.15;
        Roller(long seed, double free, double wobble) { r = new Random(seed); this.free = free; this.wobble = wobble; }
        double speed(double t, double start) {
            double s = free * Math.min(1, (t - start) / spinUp);
            for (int i = 0; i < ballAt.length; i++) {
                double b = ballAt[i];
                if (t < b || t >= b + dipSec) continue;
                double x = (t - b) / dipSec;   // down then back up
                s *= 1 - (depths == null ? depth : depths[i]) * Math.sin(Math.PI * x);
            }
            return s * (1 + wobble * (2 * r.nextDouble() - 1));
        }
    }

    static int run(IntakeDipCounter c, Roller roll, double seconds, double power, double dt) {
        int n = 0;
        for (double t = 0; t < seconds; t += dt) if (c.update(t, power, roll.speed(t, 0), false)) n++;
        return n;
    }

    static IntakeDipCounter on() { IntakeDipCounter.Config cfg = new IntakeDipCounter.Config(); cfg.enabled = true; cfg.tuned = true; return new IntakeDipCounter(cfg); }

    static void defaults() {
        IntakeDipCounter.Config c = new IntakeDipCounter.Config();
        check(!c.enabled && !c.tuned, "counter OFF and untuned by default");
        check(c.motor == IntakeDipCounter.Motor.INTAKE, "intake motor by default");
        check(c.problems().isEmpty(), "default settings are valid");
        IntakeDipCounter.Config r = IntakeDipCounter.Config.fromText(c.toText());
        check(r.toText().equals(c.toText()), "settings text round trip");
        c.motor = IntakeDipCounter.Motor.TRANSFER; c.dipFraction = 0.22; c.enabled = true; c.tuned = true;
        r = IntakeDipCounter.Config.fromText(c.toText());
        check(r.motor == IntakeDipCounter.Motor.TRANSFER && r.dipFraction == 0.22 && r.enabled && r.tuned, "changed settings survive a save");
        r = IntakeDipCounter.Config.fromText("counter.dipFraction=banana\ncounter.motor=WHEEL\ncounter.enabled=true\n");
        check(r.dipFraction == 0.15 && r.motor == IntakeDipCounter.Motor.INTAKE, "bad values keep the defaults");
        check(IntakeDipCounter.Config.fromText(null).toText().equals(new IntakeDipCounter.Config().toText()), "no file = defaults");
        c = new IntakeDipCounter.Config(); c.recoverFraction = 0.2;
        check(!c.problems().isEmpty(), "recover above the dip threshold is refused");
        BallRetention.Config h = new BallRetention.Config();
        check(!h.enabled && Math.abs(h.holdPower - 0.15) < 1e-9 && h.limit == 4, "slow hold OFF by default, 15 %, limit 4");
        BallRetention.Config hr = BallRetention.Config.fromText(c.toText() + h.toText());
        check(hr.toText().equals(h.toText()), "hold settings share the file with the counter");
        check(BallRetention.Config.fromText("hold.power=0.9\n").holdPower == 0.3, "hold power capped at 30 % from the file");
    }

    static void counting() {
        double[] dts = {0.01, 0.02, 0.035};
        for (double dt : dts) for (long seed = 1; seed <= 20; seed++) {
            Roller roll = new Roller(seed, 2400, 0.02);
            check(run(on(), roll, 6, 1, dt) == 0, "empty run, 2 % wobble: nothing counted (loop " + dt + ", seed " + seed + ")");
            roll = new Roller(seed, 2400, 0.02);
            roll.ballAt = new double[]{1.0, 1.6, 2.3, 3.0};
            check(run(on(), roll, 5, 1, dt) == 4, "4 balls, 4 counted (loop " + dt + ", seed " + seed + ")");
        }
        // Balls fed close together (0.35 s apart) still count one each.
        Roller roll = new Roller(7, 2400, 0.02);
        roll.ballAt = new double[]{1.0, 1.35, 1.7};
        check(run(on(), roll, 3, 1, 0.02) == 3, "balls 0.35 s apart: 3 counted");
        // Lower intake power, slower free speed: the dip is relative, so still counted.
        roll = new Roller(8, 900, 0.02);
        roll.ballAt = new double[]{1.0, 2.0};
        check(run(on(), roll, 3, 0.5, 0.02) == 2, "half power: still counted");
        // Spin-up from stop is not a ball.
        IntakeDipCounter c = on();
        roll = new Roller(9, 2400, 0.0);
        roll.spinUp = 0.3;
        check(run(c, roll, 2, 1, 0.02) == 0, "spin-up is not a ball");
        // describe() works before and after a dip
        check(!on().describe().isEmpty(), "describe with no dips");
        check(c.describe().contains("0 in"), "describe shows the count");
    }

    static void rejects() {
        // A stall (1 s at a 60 % drop) is a jam, not a ball.
        IntakeDipCounter c = on();
        Roller roll = new Roller(3, 2400, 0.01);
        roll.ballAt = new double[]{1.0}; roll.dipSec = 1.2; roll.depth = 0.6;
        boolean sawJam = false;
        int n = 0;
        for (double t = 0; t < 3; t += 0.02) { if (c.update(t, 1, roll.speed(t, 0), false)) n++; sawJam |= c.jamNow(); }
        check(n == 0, "a stall is not counted");
        check(c.jams() == 1 && sawJam, "a stall is reported once");
        // A bounce: two dips 0.1 s apart = one ball.
        c = on();
        roll = new Roller(4, 2400, 0.01);
        roll.ballAt = new double[]{1.0, 1.15}; roll.dipSec = 0.06;
        check(run(c, roll, 2, 1, 0.01) == 1, "a double dip within 0.2 s counts once");
        // Suppressed (ejecting / feeding), backwards and below the power floor: nothing counted.
        roll = new Roller(5, 2400, 0.01);
        roll.ballAt = new double[]{1.0, 2.0};
        c = on();
        int m = 0;
        for (double t = 0; t < 3; t += 0.02) if (c.update(t, 1, roll.speed(t, 0), true)) m++;
        check(m == 0, "suppressed: nothing counted");
        c = on(); m = 0;
        for (double t = 0; t < 3; t += 0.02) if (c.update(t, -1, roll.speed(t, 0), false)) m++;
        check(m == 0, "running backwards (L2): nothing counted");
        c = on(); m = 0;
        for (double t = 0; t < 3; t += 0.02) if (c.update(t, 0.05, roll.speed(t, 0), false)) m++;
        check(m == 0, "below the power floor: nothing counted");
        // No speed reading (encoder unplugged): nothing counted, no crash.
        c = on(); m = 0;
        for (double t = 0; t < 3; t += 0.02) if (c.update(t, 1, Double.NaN, false)) m++;
        check(m == 0, "NaN speed: nothing counted");
        c = on(); m = 0;
        for (double t = 0; t < 3; t += 0.02) if (c.update(t, 1, 0, false)) m++;
        check(m == 0, "zero speed (cable out): nothing counted");
        // A power change mid-run re-learns the free speed instead of counting the slow-down.
        c = on(); m = 0;
        Roller fast = new Roller(6, 2400, 0.01), slow = new Roller(6, 1200, 0.01);
        for (double t = 0; t < 4; t += 0.02) {
            boolean late = t >= 2;
            if (c.update(t, late ? 0.5 : 1, late ? slow.speed(t, 0) : fast.speed(t, 0), false)) m++;
        }
        check(m == 0, "power change is not a ball");
    }

    static void tuning() {
        IntakeDipTuner tu = new IntakeDipTuner();
        Roller roll = new Roller(11, 2400, 0.03);
        IntakeDipTuner.Suggestion s = tu.suggest(new IntakeDipCounter.Config(), 4);
        check(!s.ok && !s.config.enabled, "no runs: no suggestion, counter stays off");
        tu.start(IntakeDipTuner.Phase.EMPTY);
        for (double t = 0; t < 3; t += 0.02) tu.update(t, 1, roll.speed(t, 0));
        check(tu.emptySec() >= 2.0, "empty run time recorded");
        check(tu.noise() > 0.01 && tu.noise() < 0.08, "wobble recorded (" + tu.noise() + ")");
        s = tu.suggest(new IntakeDipCounter.Config(), 4);
        check(!s.ok && s.why.contains("dips"), "no balls yet: not OK (" + s.why + ")");
        check(!tu.suggest(new IntakeDipCounter.Config(), 2).ok, "fewer than 3 balls fed: not OK");
        tu.start(IntakeDipTuner.Phase.BALLS);
        roll = new Roller(12, 2400, 0.03);
        roll.ballAt = new double[]{1, 2, 3, 4};
        for (double t = 0; t < 5; t += 0.02) tu.update(t, 1, roll.speed(t, 0));
        check(tu.dips() == 4, "4 ball dips recorded (" + tu.describe() + ")");
        s = tu.suggest(new IntakeDipCounter.Config(), 4);
        check(s.ok, "clear dips: suggestion passes (" + s.why + ")");
        check(s.replayBalls == 4 && s.replayEmpty == 0, "played back: 4 of 4, 0 empty");
        check(Math.abs(s.dipsPerBall - 1) < 1e-9 && Double.isNaN(s.shaftGapSec), "one shaft: 1 dip per ball");
        check(!tu.suggest(new IntakeDipCounter.Config(), 3).ok, "wrong number fed (3 for 4): not OK");
        check(!tu.suggest(new IntakeDipCounter.Config(), 5).ok, "wrong number fed (5 for 4): not OK");
        check(s.threshold > tu.noise() && s.threshold < s.smallest, "threshold between wobble and the smallest ball");
        check(s.config.enabled && s.config.tuned && s.config.problems().isEmpty(), "passing suggestion turns the counter on");
        // The suggested settings count the same balls.
        roll = new Roller(13, 2400, 0.03);
        roll.ballAt = new double[]{1, 2, 3};
        check(run(new IntakeDipCounter(s.config), roll, 4, 1, 0.02) == 3, "suggested settings count 3 of 3");
        roll = new Roller(14, 2400, 0.03);
        check(run(new IntakeDipCounter(s.config), roll, 6, 1, 0.02) == 0, "suggested settings: empty run counts 0");
        // Tiny dips next to big wobble: refused, try the other motor.
        tu = new IntakeDipTuner();
        roll = new Roller(15, 2400, 0.05);
        tu.start(IntakeDipTuner.Phase.EMPTY);
        for (double t = 0; t < 3; t += 0.02) tu.update(t, 1, roll.speed(t, 0));
        tu.start(IntakeDipTuner.Phase.BALLS);
        roll = new Roller(16, 2400, 0.05);
        roll.ballAt = new double[]{1, 2, 3, 4}; roll.depth = 0.09;
        for (double t = 0; t < 5; t += 0.02) tu.update(t, 1, roll.speed(t, 0));
        s = tu.suggest(new IntakeDipCounter.Config(), 4);
        check(!s.ok && !s.config.enabled, "dips too close to the wobble: refused (" + s.why + ")");
        // Motor choice is kept.
        IntakeDipCounter.Config base = new IntakeDipCounter.Config(); base.motor = IntakeDipCounter.Motor.TRANSFER;
        check(tu.suggest(base, 4).config.motor == IntakeDipCounter.Motor.TRANSFER, "suggestion keeps the motor choice");
    }

    /** Two shafts on the intake motor: two dips per ball. */
    static double[] pairs(double[] balls, double shaftGap) {
        double[] t = new double[balls.length * 2];
        for (int i = 0; i < balls.length; i++) { t[2 * i] = balls[i]; t[2 * i + 1] = balls[i] + shaftGap; }
        return t;
    }

    static IntakeDipTuner tuned(long seed, double shaftGap, double[] balls, double[] depths, double dipSec) {
        IntakeDipTuner tu = new IntakeDipTuner();
        Roller roll = new Roller(seed, 2400, 0.02);
        tu.start(IntakeDipTuner.Phase.EMPTY);
        for (double t = 0; t < 3; t += 0.02) tu.update(t, 1, roll.speed(t, 0));
        tu.start(IntakeDipTuner.Phase.BALLS);
        roll = new Roller(seed + 1, 2400, 0.02);
        roll.ballAt = pairs(balls, shaftGap); roll.depths = depths; roll.dipSec = dipSec;
        for (double t = 0; t < balls[balls.length - 1] + 1.5; t += 0.02) tu.update(t, 1, roll.speed(t, 0));
        return tu;
    }

    static void twoShafts() {
        double[] four = {1, 2, 3, 4};
        // The problem: with the old 0.2 s gap, a ball whose shafts are 0.3 s apart counts twice.
        Roller roll = new Roller(31, 2400, 0.02);
        roll.ballAt = pairs(four, 0.3);
        check(run(on(), roll, 5.5, 1, 0.02) == 8, "old settings: 2 shafts 0.3 s apart count each ball twice");
        for (double gap : new double[]{0.25, 0.3, 0.45, 0.55}) for (long seed = 40; seed < 46; seed++) {
            IntakeDipTuner tu = tuned(seed * 10, gap, four, null, 0.12);
            IntakeDipTuner.Suggestion s = tu.suggest(new IntakeDipCounter.Config(), 4);
            String at = " (shaft gap " + gap + ", seed " + seed + ": " + s.why + ")";
            check(s.ok, "two shafts: suggestion passes" + at);
            check(Math.abs(s.dipsPerBall - 2) < 1e-9, "2 dips per ball" + at);
            check(Math.abs(s.shaftGapSec - gap) < 0.06, "shaft gap measured" + at);
            check(s.config.minGapSec > s.shaftGapSec && s.config.minGapSec < s.ballGapSec - 0.1, "count gap between the shafts and the next ball" + at);
            check(s.replayBalls == 4, "played back: 4 of 4" + at);
            // New balls, a bit irregular, 0.9..1.3 s apart: one count each.
            Roller r = new Roller(seed * 10 + 5, 2400, 0.02);
            r.ballAt = pairs(new double[]{1, 2.1, 3.0, 4.3, 5.4}, gap);
            check(run(new IntakeDipCounter(s.config), r, 7, 1, 0.02) == 5, "match: 5 balls, 5 counted" + at);
            r = new Roller(seed * 10 + 6, 2400, 0.02);
            check(run(new IntakeDipCounter(s.config), r, 6, 1, 0.02) == 0, "match: empty, 0 counted" + at);
            // Wrong number fed: never OK.
            check(!tu.suggest(new IntakeDipCounter.Config(), 3).ok && !tu.suggest(new IntakeDipCounter.Config(), 8).ok,
                    "wrong number fed is not OK" + at);
        }
        // Second shaft's dip much smaller than the first.
        IntakeDipTuner tu = tuned(70, 0.3, four, new double[]{0.3, 0.1, 0.3, 0.1, 0.3, 0.1, 0.3, 0.1}, 0.12);
        IntakeDipTuner.Suggestion s = tu.suggest(new IntakeDipCounter.Config(), 4);
        check(s.ok && s.replayBalls == 4, "a small second dip: still 4 of 4 (" + s.why + ")");
        Roller r = new Roller(75, 2400, 0.02);
        r.ballAt = pairs(new double[]{1, 2, 3}, 0.3); r.depths = new double[]{0.3, 0.1, 0.3, 0.1, 0.3, 0.1};
        check(run(new IntakeDipCounter(s.config), r, 4.5, 1, 0.02) == 3, "a small second dip: 3 of 3 in a match");
        // Shafts so close the dips overlap into one long dip: still one per ball, and not called a stall.
        tu = tuned(80, 0.1, four, null, 0.2);
        s = tu.suggest(new IntakeDipCounter.Config(), 4);
        check(s.ok && s.replayBalls == 4, "overlapping shaft dips: 4 of 4 (" + s.why + ")");
        r = new Roller(85, 2400, 0.02);
        r.ballAt = pairs(new double[]{1, 2, 3}, 0.1); r.dipSec = 0.2;
        IntakeDipCounter c = new IntakeDipCounter(s.config);
        check(run(c, r, 4.5, 1, 0.02) == 3 && c.jams() == 0, "overlapping shaft dips: 3 of 3, no stall");
        // A long slow second shaft (dips 0.35 s each, 0.4 s apart): the stall limit covers the whole ball.
        tu = tuned(90, 0.4, four, null, 0.35);
        s = tu.suggest(new IntakeDipCounter.Config(), 4);
        check(s.ok && s.replayBalls == 4, "long dips: 4 of 4 (" + s.why + ")");
        check(s.config.maxDipSec >= 0.6, "stall limit never under 0.6 s");
        // Balls fed too fast for the shaft gap: refused, not a wrong OK.
        tu = tuned(100, 0.5, new double[]{1, 1.7, 2.4, 3.1}, null, 0.12);
        s = tu.suggest(new IntakeDipCounter.Config(), 4);
        check(!s.ok && !s.config.enabled && s.why.contains("further apart"), "shafts 0.5 s apart, balls 0.7 s apart: refused (" + s.why + ")");
    }

    static void inventory() {
        BallInventory inv = new BallInventory();
        inv.setKnown(0, "start");
        for (int i = 1; i <= 4; i++) { check(inv.entered(4), "ball " + i + " counted"); check(inv.knownCount() == i, "count " + i); }
        check(!inv.entered(4) && inv.knownCount() == 4, "a 5th dip is refused: never above 4");
        check(inv.lastChange().contains("limit"), "refusal is explained");
        inv.released(); inv.released(); inv.released(); inv.released(); inv.released();
        check(inv.knownCount() == 0, "never below 0");
        inv.capacity = 3;
        inv.setKnown(3, "x");
        check(!inv.entered(4) && inv.knownCount() == 3, "a smaller robot capacity wins");
        inv = new BallInventory();
        check(inv.knownCount() < 0, "starts unknown");
        inv.entered(4);
        check(inv.knownCount() < 0 && inv.min() == 1, "unknown + a dip = at least 1, still unknown");
        for (int i = 0; i < 10; i++) inv.entered(4);
        check(inv.min() == 4, "unknown: lower bound stops at 4");
        // Feeding 6 balls with the counter: 4.
        IntakeDipCounter c = on();
        inv = new BallInventory(); inv.setKnown(0, "start");
        Roller roll = new Roller(21, 2400, 0.02);
        roll.ballAt = new double[]{1, 1.5, 2, 2.5, 3, 3.5};
        for (double t = 0; t < 4.5; t += 0.02) if (c.update(t, 1, roll.speed(t, 0), false)) inv.entered(4);
        check(c.counted() == 6 && inv.knownCount() == 4, "6 dips, count stays 4");
    }

    static void crossCheck() {
        IntakeCountCheck k = new IntakeCountCheck();
        k.reset(0, false);
        k.entered();
        check(!k.stage(1.0, true), "counted ball reaches the stage: fine");
        // Flicker on the same ball: one arrival.
        for (double t = 1.02; t < 1.3; t += 0.02) check(!k.stage(t, ((int) (t * 100)) % 4 != 0), "flicker is one ball");
        k.stage(1.4, false); k.stage(1.6, false);
        check(k.stage(1.7, true), "an uncounted ball at the stage = a missed dip");
        check(k.missed() == 1, "missed count");
        k.stage(1.8, false); k.stage(2.0, false);
        check(k.stage(2.1, true), "another uncounted ball");
        // The ball already at the stage at reset does not count as inside-and-not-arrived.
        k = new IntakeCountCheck();
        k.reset(2, true);
        k.stage(0.1, true);
        k.stage(0.2, false); k.stage(0.5, false);
        check(!k.stage(0.6, true), "the second preloaded ball arriving is fine");
        k.stage(0.7, false); k.stage(1.0, false);
        check(k.stage(1.1, true), "a third arrival with none counted is caught");
        // Unknown count: the check is off.
        k = new IntakeCountCheck();
        k.reset(-1, false);
        boolean any = false;
        for (int i = 0; i < 5; i++) { any |= k.stage(i, true); k.stage(i + 0.3, false); k.stage(i + 0.6, false); }
        check(!any && !k.active(), "unknown count: check off");
    }

    static void retention() {
        BallRetention h = new BallRetention(new BallRetention.Config());
        check(h.intake(0, false, false, false, 2) == 0, "off by default: no hold");
        check(h.intake(1, false, false, false, 2) == 1, "off: the ball path still drives the intake");
        h.config().enabled = true;
        check(Math.abs(h.intake(0, false, false, false, 2) - 0.15) < 1e-9, "on, 2 balls: 15 % inward");
        check(Math.abs(h.intake(0, false, false, false, 1) - 0.15) < 1e-9, "on, 1 ball: holds");
        check(Math.abs(h.intake(0, false, false, false, 3) - 0.15) < 1e-9, "on, 3 balls: holds");
        check(h.intake(0, false, false, false, 4) == 0 && h.why().contains("limit"), "at 4 (G407): brake only, never pulls in");
        check(h.intake(0, false, false, false, 5) == 0, "above the limit: brake only");
        check(h.intake(0, false, false, false, -1) == 0 && h.why().contains("unknown"), "count unknown: brake only");
        check(h.intake(0, false, false, false, 0) == 0, "empty: no hold");
        check(h.intake(0, false, true, false, 2) == 0, "shooting: no hold");
        check(h.intake(0, false, false, true, 2) == 0, "e-stop: no hold");
        check(h.intake(1, false, false, true, 2) == 0, "e-stop beats the ball path too");
        check(h.intake(0, true, false, false, 2) == 0, "L2 held: no hold");
        check(h.intake(-1, true, false, false, 2) == -1, "L2: reverse passes through untouched");
        check(h.intake(-1, true, false, false, 4) == -1, "L2 at the limit: reverse still works");
        check(h.intake(1, false, false, false, 2) == 1, "collecting: full intake, not the hold");
        h.config().holdPower = 0.9;
        check(h.intake(0, false, false, false, 2) <= 0.3, "hold never over 30 %");
        h.config().limit = 3;
        check(h.intake(0, false, false, false, 3) == 0, "a smaller limit is respected");
    }

    static void handoff() {
        BallCountHandoff.clear();
        check(BallCountHandoff.take(10) == -1, "nothing handed over");
        BallCountHandoff.set(1);
        check(BallCountHandoff.take(10) == 1, "auto count reaches TeleOp");
        check(BallCountHandoff.take(-1) == -1, "too old: ignored");
        BallCountHandoff.set(-1);
        check(BallCountHandoff.take(10) == -1, "auto ran its intake: unknown");
        BallCountHandoff.clear();
    }
}
