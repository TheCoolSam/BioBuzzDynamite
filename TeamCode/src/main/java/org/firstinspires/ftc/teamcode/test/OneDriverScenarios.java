package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.scoring.BallCountCorrection;
import org.firstinspires.ftc.teamcode.scoring.BallInventory;
import org.firstinspires.ftc.teamcode.setup.TuningDrive;

/** Setup 8 slow driving (TuningDrive) and the shared ball-count correction used by driver 1 and driver 2. */
public final class OneDriverScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    public static void main(String[] args) {
        drive();
        stillGate();
        ballCount();
        System.out.println("ONE DRIVER CHECKS PASSED (" + passed + ")");
    }

    private static double max(double[] p) { double m = 0; for (double v : p) m = Math.max(m, Math.abs(v)); return m; }

    static void drive() {
        TuningDrive d = new TuningDrive(new TuningDrive.Config());
        double[] p = d.powers(0, 0, 0, false, true, 0);
        check(max(p) == 0, "centred sticks: no power");
        p = d.powers(0.05, -0.05, 0.05, false, true, 0);
        check(max(p) == 0, "inside the deadband: no power");
        // Full forward (FTC: stick up is negative y): all four forward, at the cap.
        p = d.powers(0, -1, 0, false, true, 0);
        check(p[0] > 0 && p[1] > 0 && p[2] > 0 && p[3] > 0, "stick up drives all four forward");
        check(Math.abs(max(p) - 0.35) < 1e-9, "full stick is capped at 35 % (" + max(p) + ")");
        p = d.powers(0, -1, 0, true, true, 0);
        check(Math.abs(max(p) - 0.15) < 1e-9, "LT held caps at 15 % (" + max(p) + ")");
        // Everything at once never exceeds the cap.
        for (double a = -1; a <= 1; a += 0.25) for (double b = -1; b <= 1; b += 0.25) for (double c = -1; c <= 1; c += 0.25) {
            p = d.powers(a, b, c, false, true, 0);
            check(max(p) <= 0.35 + 1e-9, "never over the cap at " + a + "," + b + "," + c);
        }
        // Strafe right: FL and BR forward, BL and FR back (same mixing as the match TeleOp's BasicDrive).
        p = d.powers(1, 0, 0, false, true, 0);
        check(p[0] > 0 && p[1] < 0 && p[2] < 0 && p[3] > 0, "stick right strafes right");
        // Right stick right turns right (clockwise): left side forward, right side back.
        p = d.powers(0, 0, 1, false, true, 0);
        check(p[0] > 0 && p[1] > 0 && p[2] < 0 && p[3] < 0, "right stick right turns right");
        check(max(p) < 0.35, "turning is gentler than driving (" + max(p) + ")");
        // Disabled (e-stop, shot in progress, waiting for the call): zero whatever the sticks say.
        p = d.powers(1, -1, 1, false, false, 0);
        check(max(p) == 0, "disabled: no power");
        p = d.powers(Double.NaN, 0, 0, false, true, 0);
        check(max(p) == 0, "a NaN stick gives no power");
    }

    static void stillGate() {
        TuningDrive d = new TuningDrive(new TuningDrive.Config());
        check(d.still(0, 0), "never driven: still");
        d.powers(0, -1, 0, false, true, 10);
        check(!d.still(10.2, 0), "just driven: not still for 0.5 s");
        d.powers(0, 0, 0, false, true, 10.2);
        check(!d.still(10.4, 0), "sticks centred 0.4 s: not yet");
        check(d.still(10.6, 0.5), "sticks centred 0.6 s and slow: still");
        check(!d.still(10.6, 6), "still coasting at 6 in/s: not still");
        check(d.still(10.6, Double.NaN), "no odometry speed: sticks alone decide");
        // Stick activity counts even while driving is disabled (e.g. during the call).
        d.powers(0, -1, 0, false, false, 20);
        check(!d.still(20.3, 0), "moving the sticks while disabled still restarts the settle time");
    }

    static void ballCount() {
        BallInventory inv = new BallInventory();
        check(inv.knownCount() < 0, "starts unknown");
        BallCountCorrection.down(inv, "driver 1");
        check(inv.knownCount() == 0, "down from unknown: 0 (never negative)");
        BallCountCorrection.up(inv, "driver 1");
        BallCountCorrection.up(inv, "driver 1");
        check(inv.knownCount() == 2, "up twice: 2 (" + inv.knownCount() + ")");
        BallCountCorrection.down(inv, "driver 2");
        check(inv.knownCount() == 1 && inv.lastChange().startsWith("driver 2"), "down: 1, tagged with who");
        BallInventory u = new BallInventory();
        BallCountCorrection.up(u, "driver 1");
        check(u.knownCount() == 0, "first up on an unknown count confirms the lowest sure count (0), as driver 2's always did");
        BallCountCorrection.up(u, "driver 1");
        check(u.knownCount() == 1, "then +1");
    }
}
