package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.setup.TurretSystem;
import org.firstinspires.ftc.teamcode.turret.CrTurretController;
import org.firstinspires.ftc.teamcode.turret.TurretSetup;
import org.firstinspires.ftc.teamcode.turret.feedback.AbsoluteEncoderFeedback;
import org.firstinspires.ftc.teamcode.turret.feedback.AxonMultiTurnFeedback;
import org.firstinspires.ftc.teamcode.turret.feedback.TurretMeasurement;

/**
 * Phase 3 R01/R08 turret checks: feedback safety (invalid voltage before wrap, independent quadrature sign, refused
 * hand references, frozen feedback latch, power cycles), controller safety (final power bound after neutral,
 * MEASURED stopping protection, faults never "on target", e-stop recovery) and tracking feedforward. SIMULATED: a
 * first-order CR turret with friction and a neutral offset; shapes only, the real numbers come from Setup 4b/4c.
 */
public final class Phase3TurretScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    public static void main(String[] args) {
        // These checks cover the turret logic at its full range; the battery cap has its own suite (TurretCapScenarios).
        org.firstinspires.ftc.teamcode.turret.TurretCap.set(org.firstinspires.ftc.teamcode.turret.TurretCap.MAX_DEG);
        andymark();
        axon();
        freeze();
        setupFile();
        controllerBounds();
        stoppingProtection();
        tracking();
        System.out.println("PHASE 3 TURRET CHECKS PASSED (" + passed + ")");
    }

    // ---------------------------------------------------------------- sim
    /** CR turret: speed follows (power - neutral - friction) with a lag; it coasts. */
    static final class Sim {
        double x, v, neutral = 0.05, friction = 0.06, degPerSecPerPower = 700, tau = 0.08;
        void step(double p, double dt) {
            double drive = p - neutral;
            double eff = Math.abs(drive) <= friction && Math.abs(v) < 2 ? 0 : drive - Math.signum(drive) * friction;
            double vt = eff * degPerSecPerPower;
            v += (vt - v) * Math.min(1, dt / tau);
            x += v * dt;
        }
        TurretMeasurement m(double t) { return new TurretMeasurement(TurretMeasurement.Source.ANDYMARK_QUADRATURE, x, v, t, true, true, "", 0.5); }
    }

    static AbsoluteEncoderFeedback.Config encCfg(AbsoluteEncoderFeedback.Mode mode) {
        AbsoluteEncoderFeedback.Config c = new AbsoluteEncoderFeedback.Config();
        c.mode = mode; c.encoderTurnsPerTurretTurn = 1.0; c.sign = 1; c.quadSign = -1; c.voltsMin = 0.10; c.voltsMax = 1.0;
        c.zeroTurns = 0.55;   // 0 V would wrap to about -198 deg... and a band check must catch it first
        c.travelMinDeg = -128; c.travelMaxDeg = 128; c.outsideMarginDeg = 12;
        return c;
    }

    static double encVolts(AbsoluteEncoderFeedback.Config c, double deg) {
        double turns = c.zeroTurns + deg / 360;
        turns -= Math.floor(turns);
        return c.voltsMin + turns * (c.voltsMax - c.voltsMin);
    }

    static void andymark() {
        AbsoluteEncoderFeedback.Config c = encCfg(AbsoluteEncoderFeedback.Mode.ANALOG);
        AbsoluteEncoderFeedback f = new AbsoluteEncoderFeedback(c);
        check(Double.isNaN(f.analogAngle(0.0)), "analog: 0 V (unplugged) rejected BEFORE the wrap");
        check(Double.isNaN(f.analogAngle(3.3)), "analog: 3.3 V (shorted to supply) rejected");
        check(Math.abs(f.analogAngle(encVolts(c, 100)) - 100) < 0.01, "analog: 100 deg read");
        check(Math.abs(f.analogAngle(encVolts(c, -125)) + 125) < 0.01, "analog: -125 deg read (unique over +-128)");
        TurretMeasurement m = null;
        for (int i = 0; i < 6; i++) m = f.update(encVolts(c, 100), Double.NaN, i * 0.02);
        check(m.usable() && Math.abs(m.angleDeg - 100) < 0.01, "analog: power cycle at 100 deg gives 100 deg at once (absolute)");
        check(m.uncertaintyDeg == c.analogUncertaintyDeg, "analog: reports its uncertainty");
        m = f.update(0.0, Double.NaN, 0.14);
        check(!m.valid && m.fault.contains("INVALID"), "analog: unplugged wire = invalid voltage fault, not an angle");
        check(!f.referenceAt(0, 0), "analog mode: a hand centre confirm is refused");

        // Both sensors, opposite wiring: the quadrature count FALLS when the turret turns left.
        AbsoluteEncoderFeedback.Config cb = encCfg(AbsoluteEncoderFeedback.Mode.ANALOG_PLUS_QUADRATURE);
        AbsoluteEncoderFeedback g = new AbsoluteEncoderFeedback(cb);
        double t = 0;
        for (double a = 0; a <= 90; a += 2) { t += 0.02; m = g.update(encVolts(cb, a), -a / 360 * 4096 + 777, t); }
        check(m.usable() && Math.abs(m.angleDeg - 90) < 0.5, "analog+quad: independent signs agree (no false disagreement): " + m.describe());
        check(!g.referenceAt(0, 777), "analog+quad: hand confirm refused (would zero the quadrature reference)");
        cb.quadSign = 0;
        check(!new AbsoluteEncoderFeedback(cb).update(0.5, 0, 0).valid, "quadrature sign not verified = not usable");

        AbsoluteEncoderFeedback.Config cq = encCfg(AbsoluteEncoderFeedback.Mode.QUADRATURE);
        AbsoluteEncoderFeedback q = new AbsoluteEncoderFeedback(cq);
        check(!q.update(Double.NaN, 500, 0).usable(), "quadrature only: unreferenced after power-up (no assumed zero)");
        check(q.referenceAt(0, 500), "quadrature only: hand centre confirm allowed");
        m = q.update(Double.NaN, 500 - 4096 / 8.0, 0.02);
        check(m.usable() && Math.abs(m.angleDeg - 45) < 0.01, "quadrature only: own sign (-1) gives +45 deg");
    }

    static void axon() {
        AxonMultiTurnFeedback.Config c = new AxonMultiTurnFeedback.Config();
        c.voltsAtTurnStart = 0.1; c.voltsAtTurnEnd = 3.1;
        AxonMultiTurnFeedback f = new AxonMultiTurnFeedback(c);
        double t = 0;
        for (double a = 0; a < 40; a += 2) { t += 0.02; f.update(Phase2TurretScenarios.axonVolts(a, 0.3), t); }
        check(Math.abs(f.rawTurretRateDegPerSec() - 100) < 20, "Axon: raw turret speed known before a reference (" + f.rawTurretRateDegPerSec() + ")");
        for (int i = 0; i < 20; i++) { t += 0.02; f.update(Phase2TurretScenarios.axonVolts(40, 0.3), t); }
        check(Math.abs(f.rawTurretRateDegPerSec()) < 3, "Axon: raw speed settles to 0 when still");
        AxonMultiTurnFeedback cycled = new AxonMultiTurnFeedback(c);
        check(!cycled.update(Phase2TurretScenarios.axonVolts(100, 0.3), 0).usable(), "Axon: power cycle at 100 deg = NOT referenced (never assumes 0)");
        check(360 / c.servoTurnsPerTurretTurn == 144, "Axon: one shaft turn = 144 deg of turret at 2.5:1");
    }

    static void freeze() {
        TurretSystem.FeedbackFreeze z = new TurretSystem.FeedbackFreeze();
        check(!z.update(10, 0.1, 0) && !z.update(10, 0.1, 1.0), "freeze: identical readings at low power are a still turret, not a fault");
        z.update(10, 0.5, 2.0);
        check(!z.update(10, 0.5, 2.2), "freeze: not yet (0.2 s)");
        check(z.update(10, 0.5, 2.31), "freeze: no movement for 0.3 s while pushed = dead feedback");
        check(z.update(11, 0.0, 2.4), "freeze: LATCHED, a later change does not silently clear it");
        z.reset();
        check(!z.update(11, 0.5, 3.0), "freeze: explicit reset clears it");
        TurretSystem.FeedbackFreeze moving = new TurretSystem.FeedbackFreeze();
        boolean any = false;
        for (int i = 0; i <= 100; i++) any |= moving.update(i * 0.4, 0.3, i * 0.02);   // 20 deg/s, slow but moving
        check(!any, "freeze: a turret really moving (20 deg/s) is never called dead");
    }

    static void setupFile() {
        TurretSetup s = new TurretSetup();
        s.backend = TurretSetup.Backend.AXON_CR_ANDYMARK;
        s.encoder.mode = AbsoluteEncoderFeedback.Mode.ANALOG;
        s.encoder.voltsMin = 0; s.encoder.voltsMax = 1; s.encoder.zeroTurns = 0.5;
        s.neutralCalibrated = true; s.directionVerified = true;
        s.control.softMinDeg = -140; s.control.softMaxDeg = 140;
        s.limitsVerified = true; s.physicalMinDeg = -150; s.physicalMaxDeg = 150;
        CrTurretController.Config k = s.effectiveControl();
        check(k.softMinDeg == -120 && k.softMaxDeg == 120, "setup: operational +-120 caps a wider physical range");
        s.physicalMinDeg = -128; s.physicalMaxDeg = 128;
        k = s.effectiveControl();
        check(k.softMinDeg == -120 && k.softMaxDeg == 120, "setup: +-128 physical with the 8 deg margin gives the full +-120");
        s.physicalMaxDeg = 110;
        check(s.effectiveControl().softMaxDeg == 102, "setup: a smaller measured range reduces travel (never widened)");
        s.control.kA = 0.0002; s.control.kSLeft = 0.07; s.hardwareRevision = "80T/200T Axon MAX MK2 CR + am-5200 1:1";
        TurretSetup r = TurretSetup.fromText(s.toText());
        check(r.control.kA == 0.0002 && r.control.kSLeft == 0.07 && r.hardwareRevision.equals(s.hardwareRevision), "setup: new fields round trip");
        TurretSetup bad = TurretSetup.fromText(s.toText().replace("ctl.kP=0.02", "ctl.kP=fast"));
        check(!bad.usable() && bad.problems().get(0).contains("bad values"), "setup: a malformed number makes the file unusable (not a silent default)");
        TurretSetup old = TurretSetup.fromText(s.toText().replace("revision=2", "revision=1"));
        check(!old.usable(), "setup: an old revision is not used");
    }

    static CrTurretController.Config ctl() {
        CrTurretController.Config k = new CrTurretController.Config();
        k.softMinDeg = -120; k.softMaxDeg = 120; k.kP = 0.02; k.kV = 1.0 / 700; k.kD = 0.0005; k.kS = 0.06; k.neutral = 0.05;
        k.maxPower = 0.5; k.maxVelDegPerSec = 300; k.maxAccelDegPerSec2 = 1500; k.brakeDegPerSec2 = 1500;
        return k;
    }

    static void controllerBounds() {
        CrTurretController c = new CrTurretController(ctl());
        Sim s = new Sim();
        double maxAbs = 0;
        for (int i = 0; i < 200; i++) {
            CrTurretController.Output o = c.update(CrTurretController.Mode.POSITION, 110, s.m(i * 0.02), 0.02);
            maxAbs = Math.max(maxAbs, Math.abs(o.power));
            s.step(o.power, 0.02);
        }
        check(maxAbs <= 0.5 + 1e-9, "controller: final power bounded by maxPower AFTER neutral + kS (" + maxAbs + ")");
        check(Math.abs(s.x - 110) < 1.5, "controller: reaches 110 deg (" + s.x + ")");
        c.emergencyStop();
        check(c.update(CrTurretController.Mode.POSITION, 0, s.m(5), 0.02).power == 0, "controller: e-stop = zero output");
        c.clearStop();
        CrTurretController.Output o = c.update(CrTurretController.Mode.POSITION, 0, s.m(5.02), 0.02);
        check(Math.abs(o.profiledDeg - s.x) < 2, "controller: after release the profile restarts from the MEASURED angle (no jump)");
        // Stall: never "on target" when faulted.
        CrTurretController st = new CrTurretController(ctl());
        CrTurretController.Output so = null;
        for (int i = 0; i < 60; i++) so = st.update(CrTurretController.Mode.POSITION, 60, new TurretMeasurement(TurretMeasurement.Source.ANDYMARK_QUADRATURE, 0, 0, i * 0.02, true, true, ""), 0.02);
        check(so.fault && !so.onTarget && st.faulted(), "controller: stall latches a fault, never on target");
        check(st.update(CrTurretController.Mode.HOLD, 0, new TurretMeasurement(TurretMeasurement.Source.ANDYMARK_QUADRATURE, 0, 0, 2, true, true, ""), 0.02).power == 0,
                "controller: a stalled controller sends nothing");
        check(new CrTurretController(ctl()).update(CrTurretController.Mode.POSITION, 10,
                TurretMeasurement.invalid(TurretMeasurement.Source.AXON_CR_ANALOG, 0, false, "lost"), 0.02).power == 0, "controller: invalid feedback = output off (no blind centring)");
    }

    static void stoppingProtection() {
        // The turret is coasting fast toward the left limit (e.g. a bump, or a bad gain): the MEASURED check brakes.
        CrTurretController c = new CrTurretController(ctl());
        Sim s = new Sim();
        s.x = 100; s.v = 280;
        double worst = s.x;
        boolean braked = false;
        for (int i = 0; i < 100; i++) {
            CrTurretController.Output o = c.update(CrTurretController.Mode.MANUAL_VELOCITY, 300, s.m(i * 0.02), 0.02);
            braked |= o.braking;
            s.step(o.power, 0.02);
            worst = Math.max(worst, s.x);
        }
        check(braked, "stopping: the measured coast check fired");
        check(worst <= 120 + 2, "stopping: coasting turret held near the +120 limit (max " + worst + ")");
        // Never exceeds limits across a sweep of commands including far outside targets.
        for (double target : new double[]{500, -500, 119.9, -119.9}) {
            CrTurretController cc = new CrTurretController(ctl());
            Sim t = new Sim();
            double far = 0;
            for (int i = 0; i < 300; i++) { CrTurretController.Output o = cc.update(CrTurretController.Mode.POSITION, target, t.m(i * 0.02), 0.02); t.step(o.power, 0.02); far = Math.max(far, Math.abs(t.x)); }
            check(far <= 121.5, "stopping: target " + target + " stays inside +-120 (max " + far + ")");
        }
    }

    static void tracking() {
        // Chassis turning at 90 deg/s: the target angle moves at -90 deg/s. Feedforward of the target rate cuts lag.
        double errFf = trackErr(true), errNo = trackErr(false);
        check(errFf < errNo * 0.9, "tracking: target-rate feedforward cuts the lag (" + errFf + " vs " + errNo + ")");
        check(errFf < 3, "tracking: lag under 3 deg with feedforward in the sim (" + errFf + ")");
    }

    static double trackErr(boolean ff) {
        CrTurretController c = new CrTurretController(ctl());
        Sim s = new Sim();
        double target = 60, rate = -90, worst = 0;
        for (int i = 0; i < 100; i++) {
            double t = i * 0.02;
            target += rate * 0.02;
            CrTurretController.Output o = c.update(CrTurretController.Mode.POSITION, target, ff ? rate : 0, s.m(t), 0.02);
            s.step(o.power, 0.02);
            if (i > 40) worst = Math.max(worst, Math.abs(s.x - target));
        }
        return worst;
    }
}
