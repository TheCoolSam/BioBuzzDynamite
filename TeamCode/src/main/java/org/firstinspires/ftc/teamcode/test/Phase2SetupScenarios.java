package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.setup.MechanismProfiles;
import org.firstinspires.ftc.teamcode.turret.CrTurretCalibrator;
import org.firstinspires.ftc.teamcode.turret.TurretSetup;

import java.util.Arrays;

/** The measuring logic behind Setup 4b and the saved setup files, against a SIMULATED turret. */
public final class Phase2SetupScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    public static void main(String[] args) {
        unwrapAndBand();
        breakaway();
        ratioAndSpread();
        files();
        System.out.println("PHASE 2 SETUP CHECKS PASSED (" + passed + ")");
    }

    static void unwrapAndBand() {
        CrTurretCalibrator.Unwrap u = new CrTurretCalibrator.Unwrap();
        CrTurretCalibrator.Band b = new CrTurretCalibrator.Band();
        double lo = 0.05, hi = 3.2, turns = 0.3;
        for (int i = 0; i < 400; i++) {
            turns += 0.01;   // 1.2 shaft turns forward overall
            double f = turns - Math.floor(turns);
            double v = lo + f * (hi - lo);
            b.add(v);
            u.update(CrTurretCalibrator.fraction(v, lo, hi));
        }
        check(Math.abs(u.turns() - turns) < 1e-6, "unwrap counts whole turns (" + u.turns() + " vs " + turns + ")");
        check(b.complete() && Math.abs(b.lo - lo) < 0.04 && Math.abs(b.hi - hi) < 0.04, "band found from a full-turn sweep: " + b.describe());
        CrTurretCalibrator.Band part = new CrTurretCalibrator.Band();
        for (int i = 0; i < 50; i++) part.add(1 + i * 0.01);
        check(!part.complete(), "half a turn is not a band");
        for (int i = 0; i < 300; i++) u.update(CrTurretCalibrator.fraction(lo + ((turns - i * 0.02) - Math.floor(turns - i * 0.02)) * (hi - lo), lo, hi));
        check(Math.abs(u.turns() - (turns - 299 * 0.02)) < 1e-6, "unwrap counts backwards too");
        check(Double.isNaN(CrTurretCalibrator.fraction(Double.NaN, lo, hi)) && Double.isNaN(CrTurretCalibrator.fraction(1, 1, 1)), "no reading / no band gives no fraction");
    }

    /** Simulated CR turret: does not move until |power - neutral| exceeds friction. */
    static void breakaway() {
        double neutral = 0.03, friction = 0.07;
        CrTurretCalibrator.Breakaway b = new CrTurretCalibrator.Breakaway(0.04, 0.004, 0.4);
        double pos = 0;
        for (int i = 0; i < 2000 && !b.done(); i++) {
            double p = b.update(pos, 0.02);
            double eff = p - neutral;
            if (Math.abs(eff) > friction) pos += Math.signum(eff) * (Math.abs(eff) - friction) * 0.5 * 0.02 + Math.signum(eff) * 0.002;
        }
        check(b.done(), "breakaway finishes both ways");
        check(Math.abs(b.neutral() - neutral) < 0.01, "neutral offset measured (" + b.neutral() + ")");
        check(Math.abs(b.kS() - friction) < 0.01, "friction measured (" + b.kS() + ")");
        CrTurretCalibrator.Breakaway dead = new CrTurretCalibrator.Breakaway(0.04, 0.004, 0.4);
        double last = 1;
        for (int i = 0; i < 1000; i++) last = dead.update(0, 0.02);
        check(dead.failed() && last == 0 && dead.status.contains("NO MOVEMENT"), "no movement: stops at the power cap and says so");
    }

    static void ratioAndSpread() {
        check(Math.abs(CrTurretCalibrator.ratio(0.625, 90) - 2.5) < 1e-9, "ratio from a 90 deg move (2.5)");
        check(Math.abs(CrTurretCalibrator.ratio(-0.625, -90) - 2.5) < 1e-9, "ratio is the same to the right");
        check(Double.isNaN(CrTurretCalibrator.ratio(0.1, 10)), "too small a move is refused");
        check(Math.abs(CrTurretCalibrator.spread(Arrays.asList(0.2, -0.3, 0.1)) - 0.5) < 1e-9, "repeatability spread");
        check(Double.isNaN(CrTurretCalibrator.spread(Arrays.asList(0.2, Double.NaN))), "a missing reading spoils the spread");
    }

    static void files() {
        TurretSetup s = new TurretSetup();
        s.backend = TurretSetup.Backend.AXON_CR_ANALOG;
        s.servoReversed = true; s.axon.voltsAtTurnStart = 0.05; s.axon.voltsAtTurnEnd = 3.2; s.axon.servoTurnsPerTurretTurn = 2.48;
        s.control.neutral = 0.03; s.control.kS = 0.07; s.neutralCalibrated = true; s.directionVerified = true; s.ratioVerified = true;
        TurretSetup r = TurretSetup.fromText(s.toText());
        check(r.servoReversed && r.backend == TurretSetup.Backend.AXON_CR_ANALOG && Math.abs(r.axon.servoTurnsPerTurretTurn - 2.48) < 1e-9, "turret setup round-trips (incl. servo direction)");
        check(r.usable(), "measured CR setup is usable: " + r.problems());
        check(r.effectiveControl().softMaxDeg <= TurretSetup.UNVERIFIED_LIMIT_DEG, "limits not measured: conservative +-45");
        check(!TurretSetup.fromText(null).continuous(), "no file: positional servo (today's robot)");

        MechanismProfiles m = new MechanismProfiles();
        m.feeder.power = 0.8; m.feeder.reversed = true; m.feeder.stallAmps = 4.2; m.feeder.tuned = true;
        MechanismProfiles back = MechanismProfiles.fromText(m.toText());
        check(back.feeder.reversed && Math.abs(back.feeder.stallAmps - 4.2) < 1e-9 && back.feeder.tuned, "mechanism profiles round-trip");
        check(Math.abs(back.feeder.output(1, 0.02) + 0.8) < 1e-9, "profile output applies power and direction");
        back.intake.slewPerSec = 5;
        check(Math.abs(back.intake.output(1, 0.02) - 0.1) < 1e-9 && back.intake.output(0, 0.02) == 0, "slew limits starting, never stopping");
    }
}
