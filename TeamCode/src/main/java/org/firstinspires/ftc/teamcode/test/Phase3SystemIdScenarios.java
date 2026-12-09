package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.config.ProfileComparison;
import org.firstinspires.ftc.teamcode.turret.CrTurretController;
import org.firstinspires.ftc.teamcode.turret.TurretSystemId;
import org.firstinspires.ftc.teamcode.turret.feedback.TurretMeasurement;

/**
 * Phase 3 R10: turret system ID against a SIMULATED CR turret with known (made-up) friction, gain and inertia.
 * Proves the procedure recovers the simulated numbers and stays in its window; says nothing about Ragnar.
 */
public final class Phase3SystemIdScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    /** Simulated turret: deadband kS per side, speed = (p - kS)/kV at steady state, first-order lag tau, Coulomb coast. */
    static final class Plant {
        double angle, vel, ksL = 0.08, ksR = 0.11, kv = 0.0015, tau = 0.08, coastDecel = 900, neutral = 0.01;
        void step(double p, double dt) {
            double u = p - neutral;
            double target;
            if (u > ksL) target = (u - ksL) / kv; else if (u < -ksR) target = (u + ksR) / kv; else target = 0;
            if (target == 0) { double d = coastDecel * dt; vel = Math.abs(vel) <= d ? 0 : vel - Math.signum(vel) * d; }
            else vel += (target - vel) * Math.min(1, dt / tau);
            angle += vel * dt;
        }
        TurretMeasurement m(double t) { return new TurretMeasurement(TurretMeasurement.Source.AXON_CR_ANALOG, angle, vel, t, true, true, ""); }
    }

    public static void main(String[] args) {
        identify();
        aborts();
        System.out.println("PHASE 3 SYSTEM ID CHECKS PASSED (" + passed + ")");
    }

    static CrTurretController.Config baseline() {
        CrTurretController.Config k = new CrTurretController.Config();
        k.softMinDeg = -128; k.softMaxDeg = 128; k.neutral = 0.01; k.kS = 0.05; k.kP = 0.02; k.kD = 0.0008; k.maxPower = 0.8;
        return k;
    }

    static void identify() {
        Plant pl = new Plant();
        TurretSystemId id = new TurretSystemId(new TurretSystemId.Config(), baseline());
        double t = 0, dt = 0.01, minA = 0, maxA = 0;
        while (id.phase() != TurretSystemId.Phase.DONE && id.phase() != TurretSystemId.Phase.ABORTED && t < 120) {
            double p = id.update(pl.m(t), t, dt);
            pl.step(p, dt);
            t += dt;
            minA = Math.min(minA, pl.angle); maxA = Math.max(maxA, pl.angle);
        }
        check(id.phase() == TurretSystemId.Phase.DONE, "SysID: finishes (" + id.status() + ")");
        check(minA > -128 && maxA < 128, "SysID: never leaves the safe window (" + minA + ".." + maxA + ")");
        TurretSystemId.Fit f = id.result();
        check(f.usable(), "SysID: fit usable: " + f.describe());
        check(Math.abs(f.kSLeft - pl.ksL) < 0.02, "SysID: left breakaway recovered (" + f.kSLeft + ")");
        check(Math.abs(f.kSRight - pl.ksR) < 0.02, "SysID: right breakaway recovered, asymmetric (" + f.kSRight + ")");
        check(Math.abs(f.kV - pl.kv) / pl.kv < 0.2, "SysID: kV within 20% (" + f.kV + " vs " + pl.kv + ")");
        check(Math.abs(f.decelMeasured - pl.coastDecel) / pl.coastDecel < 0.35, "SysID: coast decel measured (" + f.decelMeasured + ")");
        CrTurretController.Config cand = id.candidate();
        check(cand.kV == f.kV && cand.kSLeft == f.kSLeft && cand.maxVelDegPerSec <= 0.8 * f.maxVelMeasured + 1e-9, "SysID: candidate uses measured values, 80% speed");
        check(cand.softMinDeg == -128 && cand.softMaxDeg == 128, "SysID: candidate keeps the measured limits");

        // Validation: baseline (no feedforward, wrong kS) vs candidate on the same plant.
        ProfileComparison.Result r = new ProfileComparison().compare(validate(baseline()), validate(cand));
        check(r.verdict != ProfileComparison.Verdict.NOT_ENOUGH_DATA, "SysID: enough validation trials");
        check(r.candidate.faults <= r.baseline.faults, "SysID: candidate has no more faults (" + r.candidate.describe() + " vs " + r.baseline.describe() + ")");
    }

    static java.util.List<ProfileComparison.Trial> validate(CrTurretController.Config k) {
        Plant pl = new Plant();
        TurretSystemId.Validation v = new TurretSystemId.Validation(new TurretSystemId.Config(), k);
        double t = 0, dt = 0.01;
        while (!v.done() && t < 60) { double p = v.update(pl.m(t), t, dt); pl.step(p, dt); t += dt; }
        check(v.done(), "SysID validation: all trials ran");
        return v.trials;
    }

    static void aborts() {
        Plant pl = new Plant();
        TurretSystemId id = new TurretSystemId(new TurretSystemId.Config(), baseline());
        id.update(pl.m(0), 0, 0.01);
        double p = id.update(TurretMeasurement.invalid(TurretMeasurement.Source.AXON_CR_ANALOG, 0.02, true, "wire"), 0.02, 0.01);
        check(id.phase() == TurretSystemId.Phase.ABORTED && p == baseline().neutral, "SysID: feedback loss aborts to neutral");
        // Jammed turret: breakaway never moves -> abort with a reason, not a fit.
        Plant jam = new Plant();
        jam.ksL = 0.9; jam.ksR = 0.9;
        id = new TurretSystemId(new TurretSystemId.Config(), baseline());
        double t = 0;
        while (id.phase() != TurretSystemId.Phase.ABORTED && t < 30) { jam.step(id.update(jam.m(t), t, 0.01), 0.01); t += 0.01; }
        check(id.phase() == TurretSystemId.Phase.ABORTED && id.status().contains("no motion"), "SysID: jam detected: " + id.status());
        boolean threw = false;
        try { CrTurretController.Config k = baseline(); k.softMinDeg = -20; k.softMaxDeg = 20; new TurretSystemId(new TurretSystemId.Config(), k); } catch (IllegalArgumentException e) { threw = true; }
        check(threw, "SysID: refuses to run without room (limits not measured)");
    }
}
