package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.scoring.BallInventory;
import org.firstinspires.ftc.teamcode.scoring.EncoderCheck;
import org.firstinspires.ftc.teamcode.scoring.IntakeDipCounter;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer;

/** Desktop checks: the robot runs without the intake motor's encoder (no ball count), and the counter turns itself off. */
public final class IntakeEncoderScenarios {
    private static int passed;
    private static final double DT = 0.02;

    private static void check(boolean ok, String what) {
        if (!ok) throw new AssertionError("FAILED: " + what);
        passed++;
    }

    public static void main(String[] args) {
        noEncoderIsSpotted();
        workingEncoderIsKept();
        counterNeverCountsOnZeroSpeed();
        unknownCountStillShoots();
        System.out.println("INTAKE ENCODER CHECKS PASSED (" + passed + ")");
    }

    /** Encoder unplugged: speed is 0 while the intake runs. Off after about 1.3 s of running, never before. */
    private static void noEncoderIsSpotted() {
        EncoderCheck e = new EncoderCheck();
        double t = 0, deadAt = Double.NaN;
        for (int i = 0; i < 200; i++, t += DT) if (e.update(t, 1.0, 0.0) && Double.isNaN(deadAt)) deadAt = t;
        check(Double.isFinite(deadAt) && deadAt >= 1.25 && deadAt <= 1.4, "no encoder: off after ~1.3 s of running (" + deadAt + ")");
        check(e.update(t, 0, 500), "stays off for the rest of the run");

        // Short intake taps never add up: it has to be 1 s of running in a row.
        e = new EncoderCheck(); t = 0;
        boolean any = false;
        for (int k = 0; k < 20; k++) {
            for (int i = 0; i < 40; i++, t += DT) any |= e.update(t, 1.0, 0.0);   // 0.8 s on
            for (int i = 0; i < 10; i++, t += DT) any |= e.update(t, 0.0, 0.0);   // 0.2 s off
        }
        check(!any, "taps under 1.3 s never switch the counter off");

        // NaN speed (read failed) counts as no reading.
        e = new EncoderCheck(); t = 0; any = false;
        for (int i = 0; i < 100; i++, t += DT) any |= e.update(t, -1.0, Double.NaN);
        check(any, "unreadable speed while running also switches it off");
    }

    /** A plugged-in encoder with normal ball dips (speed dips to 60 % for 0.2 s) is never switched off. */
    private static void workingEncoderIsKept() {
        EncoderCheck e = new EncoderCheck();
        double t = 0;
        boolean any = false;
        for (int i = 0; i < 1500; i++, t += DT) {
            double speed = 2000;
            if (t > 0.1 && t < 0.3) speed = 400 * t / 0.3;   // spinning up
            if ((i % 100) > 40 && (i % 100) < 50) speed = 1200;   // a ball
            any |= e.update(t, 1.0, speed);
        }
        check(!any, "working encoder: counter stays on through 30 s of collecting");
        // Spin-up from 0: the first 0.3 s may read 0.
        e = new EncoderCheck(); t = 0; any = false;
        for (int i = 0; i < 100; i++, t += DT) any |= e.update(t, 1.0, t < 0.25 ? 0 : 1500);
        check(!any, "slow spin-up is not mistaken for a missing encoder");
    }

    /** Even before it is switched off, a 0 speed never counts a ball or reports a stall. */
    private static void counterNeverCountsOnZeroSpeed() {
        IntakeDipCounter.Config c = new IntakeDipCounter.Config();
        c.enabled = true; c.tuned = true;
        IntakeDipCounter k = new IntakeDipCounter(c);
        double t = 0;
        int counts = 0, stalls = 0;
        for (int i = 0; i < 1000; i++, t += DT) { if (k.update(t, 1.0, 0.0, false)) counts++; if (k.jamNow()) stalls++; }
        check(counts == 0 && stalls == 0, "0 speed: no balls counted, no stalls (" + counts + ", " + stalls + ")");
    }

    /** With the counter off the count is unknown, and an unknown count never stops the shoot button. */
    private static void unknownCountStillShoots() {
        BallInventory inv = new BallInventory();
        inv.setKnown(0, "start");
        inv.setUnknown("ball counter off: no encoder reading");
        check(inv.knownCount() < 0, "counter off: count is unknown, not 0");
        ScoringSequencer.Input in = new ScoringSequencer.Input();
        in.knownBalls = inv.knownCount();
        check(in.knownBalls != 0, "unknown count passes the shoot gate (it only stops on a known 0)");
    }
}
