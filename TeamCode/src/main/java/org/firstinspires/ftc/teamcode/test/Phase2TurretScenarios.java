package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.turret.CrTurretController;
import org.firstinspires.ftc.teamcode.turret.TurretSetup;
import org.firstinspires.ftc.teamcode.turret.feedback.AbsoluteEncoderFeedback;
import org.firstinspires.ftc.teamcode.turret.feedback.AxonMultiTurnFeedback;
import org.firstinspires.ftc.teamcode.turret.feedback.FeedbackCrossCheck;
import org.firstinspires.ftc.teamcode.turret.feedback.TurretMeasurement;

import java.util.List;

/**
 * Phase 2 turret: feedback backends (Axon CR multi-turn, AndyMark am-5200), cross-check, CR controller, setup file.
 * SIMULATED: a first-order turret model and synthetic sensor voltages. Shape only; the real numbers come from Setup 4.
 */
public final class Phase2TurretScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    private static void near(double a, double b, double tol, String what) { check(Math.abs(a - b) <= tol, what + " (" + a + " vs " + b + ")"); }

    public static void main(String[] args) {
        // These checks cover the turret logic at its full range; the battery cap has its own suite (TurretCapScenarios).
        org.firstinspires.ftc.teamcode.turret.TurretCap.set(org.firstinspires.ftc.teamcode.turret.TurretCap.MAX_DEG);
        axon();
        andymark();
        crossCheck();
        controller();
        setupFile();
        System.out.println("PHASE 2 TURRET CHECKS PASSED (" + passed + ")");
    }

    // ---------------------------------------------------------------- Axon CR 4th wire
    static AxonMultiTurnFeedback.Config axonCfg() {
        AxonMultiTurnFeedback.Config c = new AxonMultiTurnFeedback.Config();
        c.voltsAtTurnStart = 0.1; c.voltsAtTurnEnd = 3.1; c.sign = 1; c.maxShaftTurnsPerSec = 2.0;
        return c;
    }

    /** Volts for a turret angle (deg, + left), with the shaft at fraction z when the turret is at 0. */
    static double axonVolts(double turretDeg, double z) {
        double shaft = z + turretDeg / 360 * 2.5;
        shaft -= Math.floor(shaft);
        return 0.1 + 3.0 * shaft;
    }

    static void axon() {
        AxonMultiTurnFeedback f = new AxonMultiTurnFeedback(axonCfg());
        TurretMeasurement m = f.update(axonVolts(0, 0.93), 0);
        check(!m.valid && !m.referenced, "Axon: not usable before the centre is confirmed");
        check(m.fault.contains("NOT REFERENCED"), "Axon: says why");
        check(f.referenceAt(0), "Axon: centre confirm accepted after one reading");
        // Sweep +125 deg and back to -125 deg at 200 deg/s, 20 ms loops: passes the analog wrap many times.
        double t = 0, a = 0;
        for (; a < 125; a += 4) { t += 0.02; m = f.update(axonVolts(a, 0.93), t); }
        near(m.angleDeg, 124, 0.6, "Axon: counts turns across the voltage wrap (up)");
        for (; a > -125; a -= 4) { t += 0.02; m = f.update(axonVolts(a, 0.93), t); }
        near(m.angleDeg, -124, 0.6, "Axon: counts turns across the wrap (down)");
        check(m.usable(), "Axon: still usable after 3 wraps");
        near(m.velocityDegPerSec, -200, 20, "Axon: velocity from measured sample spacing");
        // Measured time, not loop count: uneven loops give the same angle.
        AxonMultiTurnFeedback g = new AxonMultiTurnFeedback(axonCfg());
        g.update(axonVolts(0, 0.2), 0); g.referenceAt(0);
        double tt = 0;
        for (int i = 0; i < 40; i++) { tt += (i % 3 == 0) ? 0.035 : 0.012; m = g.update(axonVolts(150 * tt, 0.2), tt); }
        near(m.angleDeg, 150 * tt, 0.6, "Axon: uneven loop spacing still tracks");
        // Impossible step.
        m = g.update(axonVolts(150 * tt + 60, 0.2), tt + 0.01);
        check(!m.valid && !m.referenced && m.fault.contains("IMPOSSIBLE"), "Axon: impossible step latches and drops the reference");
        m = g.update(axonVolts(150 * tt + 60, 0.2), tt + 0.03);
        check(!m.valid, "Axon: stays invalid after the step (no silent continue)");
        g.update(axonVolts(0, 0.2), tt + 0.5);   // driver puts it back on the centre mark
        check(g.referenceAt(0), "Axon: re-centre + confirm recovers");
        check(g.update(axonVolts(0, 0.2), tt + 0.52).usable(), "Axon: usable again after re-confirm");
        // A long gap (shaft could have turned half a turn) is not trusted.
        AxonMultiTurnFeedback h = new AxonMultiTurnFeedback(axonCfg());
        h.update(axonVolts(0, 0.5), 0); h.referenceAt(0);
        m = h.update(axonVolts(10, 0.5), 0.3);
        check(!m.valid && m.fault.contains("GAP"), "Axon: dropped samples long enough to miscount = fault");
        // Out of band (unplugged reads ~0 V).
        AxonMultiTurnFeedback u = new AxonMultiTurnFeedback(axonCfg());
        u.update(axonVolts(0, 0.5), 0); u.referenceAt(0);
        check(!u.update(-0.5, 0.02).valid, "Axon: out-of-band voltage = fault");
        // Uncalibrated config refuses.
        AxonMultiTurnFeedback none = new AxonMultiTurnFeedback(new AxonMultiTurnFeedback.Config());
        check(!none.update(1.0, 0).valid && !none.referenceAt(0), "Axon: uncalibrated never valid");
        // Incorrect startup reference: confirming at the wrong place offsets by the error, and the candidates show the 144 deg ambiguity.
        AxonMultiTurnFeedback w = new AxonMultiTurnFeedback(axonCfg());
        w.update(axonVolts(100, 0.3), 0);
        List<Double> cand = w.candidates(-125, 125, 0.3);
        check(cand.size() == 2, "Axon: one reading at 100 deg could also be -44 deg (144 deg period) -> " + cand);
        w.referenceAt(0);   // driver confirmed although the turret was really at 100 deg
        near(w.update(axonVolts(110, 0.3), 0.05).angleDeg, 10, 0.5, "Axon: a wrong centre confirm shifts every angle by the error (why the mark matters)");
        check(w.referenceFromEstimate(140, -150, 150, 0.3).contains("off"), "Axon: estimate reference off by default");
        AxonMultiTurnFeedback.Config ec = axonCfg(); ec.allowEstimateReference = true; ec.estimateToleranceDeg = 20;
        AxonMultiTurnFeedback e = new AxonMultiTurnFeedback(ec);
        e.update(axonVolts(100, 0.3), 0);
        check(e.referenceFromEstimate(95, -125, 125, 0.3).isEmpty(), "Axon: estimate picks the unique candidate");
        near(e.update(axonVolts(100, 0.3), 0.02).angleDeg, 100, 0.5, "Axon: estimate reference gives the right angle");
        AxonMultiTurnFeedback.Config tight = axonCfg(); tight.allowEstimateReference = true; tight.estimateToleranceDeg = 80;
        AxonMultiTurnFeedback amb = new AxonMultiTurnFeedback(tight);
        amb.update(axonVolts(30, 0.3), 0);
        check(!amb.referenceFromEstimate(-42, -125, 125, 0.3).isEmpty(), "Axon: estimate rejected when two candidates fit");
    }

    // ---------------------------------------------------------------- AndyMark am-5200
    static AbsoluteEncoderFeedback.Config encCfg(AbsoluteEncoderFeedback.Mode mode) {
        AbsoluteEncoderFeedback.Config c = new AbsoluteEncoderFeedback.Config();
        c.mode = mode; c.encoderTurnsPerTurretTurn = 1.0; c.sign = 1; c.quadSign = 1; c.voltsMin = 0.0; c.voltsMax = 1.0;
        c.zeroTurns = 0.5;   // wrap point (0 V / 1 V) is straight BEHIND the turret
        c.travelMinDeg = -125; c.travelMaxDeg = 125; c.outsideMarginDeg = 15;
        return c;
    }

    static double encVolts(double deg) { double t = 0.5 + deg / 360; t -= Math.floor(t); return t; }

    static double counts(double deg) { return deg / 360 * 4096 + 777; }   // arbitrary power-up offset

    static void andymark() {
        AbsoluteEncoderFeedback a = new AbsoluteEncoderFeedback(encCfg(AbsoluteEncoderFeedback.Mode.ANALOG));
        TurretMeasurement m = a.update(encVolts(73), Double.NaN, 0);
        check(m.usable(), "AndyMark analog: absolute, usable at once");
        near(m.angleDeg, 73, 0.01, "AndyMark analog: angle");
        m = a.update(0.0, Double.NaN, 0.02);
        check(!m.valid && m.fault.contains("OUTSIDE"), "AndyMark analog: 0 V (unplugged) lands in the rear = fault");
        for (int i = 1; i <= 4; i++) check(!a.update(encVolts(73), Double.NaN, 0.02 + 0.02 * i).valid, "AndyMark analog: recovering " + i);
        check(a.update(encVolts(73), Double.NaN, 0.12).usable(), "AndyMark analog: recovers after 5 good readings");
        near(a.analogAngle(encVolts(-120)), -120, 0.01, "AndyMark analog: -120 deg");
        // Analog alone is NOT absolute if the encoder turns more than once over the travel.
        AbsoluteEncoderFeedback.Config r = encCfg(AbsoluteEncoderFeedback.Mode.ANALOG); r.encoderTurnsPerTurretTurn = 2.5;
        check(!r.problems().isEmpty(), "AndyMark: analog-only refused when one encoder turn does not cover the travel");

        // Analog + quadrature: reference from the analog, fine angle from the quadrature, compare.
        AbsoluteEncoderFeedback b = new AbsoluteEncoderFeedback(encCfg(AbsoluteEncoderFeedback.Mode.ANALOG_PLUS_QUADRATURE));
        double t = 0;
        for (int i = 0; i < 4; i++) { t += 0.02; check(!b.update(encVolts(10), counts(10), t).valid, "AndyMark both: waits for steady analog " + i); }
        t += 0.02; m = b.update(encVolts(10), counts(10), t);
        check(m.usable(), "AndyMark both: usable after the analog settles");
        for (double d = 10; d <= 110; d += 5) { t += 0.02; m = b.update(encVolts(d) + 0.002, counts(d), t); }
        near(m.angleDeg, 110, 0.1, "AndyMark both: quadrature angle (analog noise ignored)");
        // Slipping: quadrature drifts away from the analog.
        for (int i = 0; i < 20; i++) { t += 0.02; m = b.update(encVolts(110), counts(110) + 200, t); }
        check(!m.valid && m.fault.contains("DISAGREE"), "AndyMark both: disagreement is a fault, not a silent correction");

        // Quadrature only: incremental, needs the centre mark.
        AbsoluteEncoderFeedback q = new AbsoluteEncoderFeedback(encCfg(AbsoluteEncoderFeedback.Mode.QUADRATURE));
        m = q.update(Double.NaN, counts(0), 0);
        check(!m.valid && !m.referenced, "AndyMark quadrature: not absolute, never valid before the centre confirm");
        check(q.referenceAt(0, counts(0)), "AndyMark quadrature: centre confirm");
        m = q.update(Double.NaN, counts(-90), 0.2);
        near(m.angleDeg, -90, 0.01, "AndyMark quadrature: angle after reference");
        m = q.update(Double.NaN, counts(-90), 0.6);
        check(!m.valid && m.fault.contains("STALE"), "AndyMark: stale feedback detected");
    }

    static void crossCheck() {
        FeedbackCrossCheck x = new FeedbackCrossCheck(2, 6, 0.3);
        TurretMeasurement a = new TurretMeasurement(TurretMeasurement.Source.ANDYMARK_ABSOLUTE, 30, 0, 0, true, true, "");
        TurretMeasurement b = new TurretMeasurement(TurretMeasurement.Source.AXON_CR_ANALOG, 33, 0, 0, true, true, "");
        check(!x.update(a, b, 0) && x.describe().contains("WARNING"), "Cross-check: 3 deg = warning only");
        TurretMeasurement c = new TurretMeasurement(TurretMeasurement.Source.AXON_CR_ANALOG, 40, 0, 0, true, true, "");
        check(!x.update(a, c, 1.0), "Cross-check: big difference, not yet long enough");
        check(x.update(a, c, 1.4), "Cross-check: persistent disagreement = fault");
        x.clear();
        check(!x.faulted(), "Cross-check: cleared after re-reference");
    }

    // ---------------------------------------------------------------- CR controller on a simple plant
    /** First-order turret: speed follows power * 400 deg/s with 60 ms lag; dead zone below 0.06 power. */
    static final class Plant {
        double x, v;
        boolean jammed;
        void step(double power, double dt) {
            double eff = Math.abs(power) < 0.06 ? 0 : power - Math.signum(power) * 0.06;
            double vTarget = jammed ? 0 : eff * 400;
            v += (vTarget - v) * Math.min(1, dt / 0.06);
            x += v * dt;
        }
        TurretMeasurement m(double t) { return new TurretMeasurement(TurretMeasurement.Source.AXON_CR_ANALOG, x, v, t, true, true, ""); }
    }

    static CrTurretController.Config ctl() {
        CrTurretController.Config k = new CrTurretController.Config();
        k.softMinDeg = -120; k.softMaxDeg = 120; k.kP = 0.03; k.kV = 1.0 / 400; k.kD = 0.0004; k.kS = 0.06;
        k.maxVelDegPerSec = 250; k.maxAccelDegPerSec2 = 1200; k.brakeDegPerSec2 = 1200;
        return k;
    }

    static void controller() {
        Plant p = new Plant();
        CrTurretController c = new CrTurretController(ctl());
        double t = 0, peak = 0;
        CrTurretController.Output o = null;
        for (int i = 0; i < 100; i++) { t += 0.02; o = c.update(CrTurretController.Mode.POSITION, 100, p.m(t), 0.02); p.step(o.power, 0.02); peak = Math.max(peak, p.x); }
        near(p.x, 100, 1.5, "CR: reaches 100 deg in 2 s");
        check(peak < 104, "CR: little overshoot (" + peak + ")");
        // Target beyond the limit is clamped, never wrapped.
        for (int i = 0; i < 100; i++) { t += 0.02; o = c.update(CrTurretController.Mode.POSITION, 200, p.m(t), 0.02); p.step(o.power, 0.02); }
        check(p.x <= 121 && o.atLimit, "CR: target 200 stops at the soft limit (" + p.x + ")");
        // From +100 to -170 (rear): goes the long way inside the limits, ends at the min limit, never above +121.
        double max = -999;
        for (int i = 0; i < 200; i++) { t += 0.02; o = c.update(CrTurretController.Mode.POSITION, -170, p.m(t), 0.02); p.step(o.power, 0.02); max = Math.max(max, p.x); }
        check(p.x >= -121.5 && p.x < -115 && max <= 121, "CR: never through the rear region (" + p.x + ")");
        // Invalid feedback: power off at once, no return-to-centre.
        o = c.update(CrTurretController.Mode.POSITION, 0, TurretMeasurement.invalid(TurretMeasurement.Source.AXON_CR_ANALOG, t, false, "x"), 0.02);
        check(o.power == 0 && o.fault, "CR: invalid feedback = output off");
        // Unreferenced: also off.
        o = c.update(CrTurretController.Mode.POSITION, 0, new TurretMeasurement(TurretMeasurement.Source.AXON_CR_ANALOG, 5, 0, t, true, false, ""), 0.02);
        check(o.power == 0 && o.fault, "CR: unreferenced = output off");
        // E-stop and release.
        c.emergencyStop();
        o = c.update(CrTurretController.Mode.POSITION, 0, p.m(t), 0.02);
        check(o.power == 0 && o.status.contains("EMERGENCY"), "CR: e-stop");
        c.clearStop();
        o = c.update(CrTurretController.Mode.POSITION, 0, p.m(t), 0.02);
        check(o.power != 0, "CR: e-stop released drives again");
        // Stall.
        p.jammed = true;
        for (int i = 0; i < 60; i++) { t += 0.02; o = c.update(CrTurretController.Mode.POSITION, 60, p.m(t), 0.02); p.step(o.power, 0.02); }
        check(o.fault && o.power == 0 && o.status.contains("STALL"), "CR: stall latches and stops");
        p.jammed = false;
        c.clearStop();
        // Manual velocity stops when the stick is released.
        for (int i = 0; i < 25; i++) { t += 0.02; o = c.update(CrTurretController.Mode.MANUAL_VELOCITY, 120, p.m(t), 0.02); p.step(o.power, 0.02); }
        double atRelease = p.x;
        for (int i = 0; i < 40; i++) { t += 0.02; o = c.update(CrTurretController.Mode.MANUAL_VELOCITY, 0, p.m(t), 0.02); p.step(o.power, 0.02); }
        check(Math.abs(p.x - atRelease) < 25 && Math.abs(p.v) < 5, "CR: manual stops after release (" + (p.x - atRelease) + ")");
        // Fast toward the limit: stopping distance keeps it inside.
        Plant f = new Plant(); f.x = 60;
        CrTurretController.Config k = ctl(); k.maxVelDegPerSec = 400;
        CrTurretController fc = new CrTurretController(k);
        double mx = 0;
        for (int i = 0; i < 100; i++) { t += 0.02; o = fc.update(CrTurretController.Mode.MANUAL_VELOCITY, 400, f.m(t), 0.02); f.step(o.power, 0.02); mx = Math.max(mx, f.x); }
        check(mx <= 120 + 0.75 * org.firstinspires.ftc.teamcode.turret.TurretSetup.LIMIT_MARGIN_DEG, "CR: braking keeps a fast manual move within the limit margin (" + mx + ")");
        boolean threw = false;
        try { CrTurretController.Config bad = ctl(); bad.softMinDeg = 10; new CrTurretController(bad); } catch (IllegalArgumentException ex) { threw = true; }
        check(threw, "CR: bad limits refused");
    }

    static void setupFile() {
        TurretSetup none = TurretSetup.fromText(null);
        check(none.backend == TurretSetup.Backend.POSITIONAL_SERVO && none.usable(), "Setup: no file = today's positional servo");
        check(none.describe().contains("NOT reach 250"), "Setup: positional fallback says it does not meet 250 deg");
        TurretSetup s = new TurretSetup();
        s.backend = TurretSetup.Backend.AXON_CR_ANALOG;
        check(!s.usable(), "Setup: CR without calibration is not usable");
        s.axon.voltsAtTurnStart = 0.1; s.axon.voltsAtTurnEnd = 3.1; s.neutralCalibrated = true; s.directionVerified = true;
        s.control.softMinDeg = -125; s.control.softMaxDeg = 125;
        check(s.usable(), "Setup: CR usable once calibrated: " + s.problems());
        CrTurretController.Config eff = s.effectiveControl();
        check(eff.softMinDeg == -45 && eff.softMaxDeg == 45, "Setup: +-45 deg until the limits are measured");
        s.limitsVerified = true; s.physicalMinDeg = -126; s.physicalMaxDeg = 125;   // Phase 3: inside the +-120 operational cap
        eff = s.effectiveControl();
        near(eff.softMinDeg, -118, 1e-9, "Setup: soft min inside physical by the margin");
        near(eff.softMaxDeg, 117, 1e-9, "Setup: soft max inside physical by the margin");
        TurretSetup r = TurretSetup.fromText(s.toText());
        check(r.backend == s.backend && r.usable() && r.limitsVerified, "Setup: save/load round trip");
        near(r.effectiveControl().softMaxDeg, 117, 1e-9, "Setup: round trip limits");
        check(!TurretSetup.fromText("revision=0\nbackend=AXON_CR_ANALOG\n").usable(), "Setup: old revision refused");
        check(!TurretSetup.fromText("revision=1\nbackend=WARP_DRIVE\n").usable(), "Setup: unknown backend refused");
    }
}
