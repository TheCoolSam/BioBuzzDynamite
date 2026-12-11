package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.turret.TurretSetup;
import org.firstinspires.ftc.teamcode.turret.feedback.PairedTurretAngle;
import org.firstinspires.ftc.teamcode.turret.feedback.PairingCalibrator;

import java.util.Random;

/** Axon (2.5:1) + HexBore pairing: the true turret angle at power-up. Desktop only, simulated sensors. */
public final class TurretPairingScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    public static void main(String[] args) {
        separation();
        noisyFullTravel();
        refusals();
        tracker();
        setupText();
        calibrator();
        ratioTable();
        System.out.println("TURRET PAIRING CHECKS PASSED (" + passed + ")");
    }

    /** A set-up pairing with Axon 2.5 and encoder 4, both zeros and signs as given. */
    static PairedTurretAngle.Config cfg(double encRatio, int axonSign, int encSign, double axonZero, double encZero) {
        PairedTurretAngle.Config c = new PairedTurretAngle.Config();
        c.enabled = true; c.verified = true;
        c.axonRatio = 2.5; c.axonSign = axonSign; c.axonZero = axonZero;
        c.encRatio = encRatio; c.encSign = encSign; c.encZero = encZero;
        c.encVoltsMin = 0.01; c.encVoltsMax = 0.99;
        c.searchMinDeg = -140; c.searchMaxDeg = 140;
        return c;
    }

    static double frac(double x) { return x - Math.floor(x); }

    /** What each sensor would read at this true turret angle. */
    static double axonReading(PairedTurretAngle.Config c, double deg) { return frac(c.axonZero + c.axonSign * c.axonRatio * deg / 360); }

    static double encReading(PairedTurretAngle.Config c, double trueRatio, double deg) { return frac(c.encZero + c.encSign * trueRatio * deg / 360); }

    static void separation() {
        double s = PairedTurretAngle.minSeparationDeg(2.5, 4, 280);
        check(Math.abs(s - 36) < 1e-6, "2.5 and 4 over 280 deg: the closest wrong angle misses by 36 deg (" + s + ")");
        check(PairedTurretAngle.minSeparationDeg(2.5, 2.5, 280) < 1e-6, "equal ratios: no separation");
        check(PairedTurretAngle.minSeparationDeg(2.5, 5, 280) < 1e-6, "encoder at 2 x Axon: no separation");
        check(PairedTurretAngle.minSeparationDeg(2.5, 7.5, 280) < 1e-6, "encoder at 3 x Axon: no separation");
        check(PairedTurretAngle.minSeparationDeg(2.5, 4, 100) == Double.POSITIVE_INFINITY, "travel under 144 deg: the Axon alone is unique");
        check(cfg(4, 1, 1, 0.3, 0.7).problems().isEmpty(), "2.5 / 4 is usable");
        PairedTurretAngle.Config bad = cfg(5, 1, 1, 0.3, 0.7);
        check(!bad.problems().isEmpty() && bad.problems().get(0).contains("cannot tell"), "2.5 / 5 refused by the settings check: " + bad.problems());
        check(!cfg(4.8, 1, 1, 0, 0).unique() && cfg(4.5, 1, 1, 0, 0).unique(), "2.5 / 4.8: 6 deg apart is too close; 4.5 (16 deg) just passes");
    }

    /** 2.5 / 4 over the whole travel, every sign combination, realistic noise: always right or refused, never wrong. */
    static void noisyFullTravel() {
        Random rnd = new Random(7);
        int solved = 0, total = 0, wrong = 0;
        double worst = 0;
        for (int signs = 0; signs < 4; signs++) {
            PairedTurretAngle.Config c = cfg(4, signs % 2 == 0 ? 1 : -1, signs < 2 ? 1 : -1, rnd.nextDouble(), rnd.nextDouble());
            for (double deg = -135; deg <= 135; deg += 0.5) {
                total++;
                // Noise: Axon ADC +-0.5 deg of shaft; encoder ADC +-1 deg of shaft; gear backlash +-1 deg of turret on each.
                double a = frac(axonReading(c, deg + (rnd.nextDouble() * 2 - 1)) + (rnd.nextDouble() * 2 - 1) * 0.5 / 360);
                double e = frac(encReading(c, 4, deg + (rnd.nextDouble() * 2 - 1)) + (rnd.nextDouble() * 2 - 1) / 360);
                PairedTurretAngle.Result r = PairedTurretAngle.solve(c, a, e);
                if (!r.ok) continue;
                solved++;
                double err = Math.abs(r.angleDeg - deg);
                worst = Math.max(worst, err);
                if (err > 3) wrong++;
            }
        }
        check(wrong == 0, "never a wrong angle with noise (" + wrong + " wrong)");
        check(solved == total, "every angle -135..+135 found with realistic noise (" + solved + "/" + total + ")");
        check(worst < 2, "within 2 deg everywhere (worst " + worst + ")");
        // The exact middle of the travel and both ends.
        PairedTurretAngle.Config c = cfg(4, 1, -1, 0.82, 0.11);
        for (double deg : new double[]{0, 120, -120, 72, -72, 137}) {
            PairedTurretAngle.Result r = PairedTurretAngle.solve(c, axonReading(c, deg), encReading(c, 4, deg));
            check(r.ok && Math.abs(r.angleDeg - deg) < 1e-6 && r.runnerUpDeg > 30, "exact at " + deg + ": " + r.describe());
        }
    }

    static void refusals() {
        PairedTurretAngle.Config c = cfg(4, 1, 1, 0.25, 0.6);
        check(!PairedTurretAngle.solve(c, Double.NaN, 0.5).ok, "no Axon reading: refused");
        check(!PairedTurretAngle.solve(c, 0.5, Double.NaN).ok, "no encoder reading: refused");
        check(Double.isNaN(PairedTurretAngle.encoderFraction(c, 2.5)) && Double.isNaN(PairedTurretAngle.encoderFraction(c, -0.3)), "voltage outside the band = no reading");
        // A slipped encoder gear (30 deg of encoder shaft = 7.5 deg of turret): refused, never a wrong answer.
        Random rnd = new Random(3);
        int refused = 0, n = 0;
        for (double deg = -135; deg <= 135; deg += 1) {
            n++;
            PairedTurretAngle.Result r = PairedTurretAngle.solve(c, axonReading(c, deg), frac(encReading(c, 4, deg) + 30 / 360.0));
            if (!r.ok) refused++;
            else check(Math.abs(r.angleDeg - deg) < 3, "slipped encoder never gives a wrong angle");
        }
        check(refused == n, "slipped encoder (7.5 deg): refused everywhere (" + refused + "/" + n + ")");
        // The real ratio is not what the settings say (4.2 vs 4): refused away from the centre, right near it.
        for (double deg = -135; deg <= 135; deg += 1) {
            PairedTurretAngle.Result r = PairedTurretAngle.solve(c, axonReading(c, deg), encReading(c, 4.2, deg));
            check(!r.ok || Math.abs(r.angleDeg - deg) < 1e-6, "wrong ratio setting never gives a wrong angle at " + deg);
        }
        check(!PairedTurretAngle.solve(c, axonReading(c, 120), encReading(c, 4.2, 120)).ok, "wrong ratio setting: refused at 120 deg");
        PairedTurretAngle.Config unset = cfg(4, 1, 0, 0.25, 0.6);
        check(!PairedTurretAngle.solve(unset, 0.3, 0.3).ok && PairedTurretAngle.solve(unset, 0.3, 0.3).why.contains("direction"), "encoder direction not measured: refused");
    }

    static void tracker() {
        PairedTurretAngle.Config c = cfg(4, 1, 1, 0.25, 0.6);
        double deg = 63;
        PairedTurretAngle.Tracker t = new PairedTurretAngle.Tracker(c);
        double got = Double.NaN;
        for (int i = 0; i < 30 && Double.isNaN(got); i++) got = t.beforeReference(axonReading(c, deg), encReading(c, 4, deg), 0, i * 0.02);
        check(Math.abs(got - deg) < 1e-6 && t.warning().isEmpty(), "still turret: angle found after a steady run (" + got + ")");
        PairedTurretAngle.Tracker moving = new PairedTurretAngle.Tracker(c);
        boolean any = false;
        for (int i = 0; i < 30; i++) any |= Double.isFinite(moving.beforeReference(axonReading(c, deg), encReading(c, 4, deg), 20, i * 0.02));
        check(!any, "turret moving: no reference");
        PairedTurretAngle.Tracker quick = new PairedTurretAngle.Tracker(c);
        boolean early = false;
        for (int i = 0; i < 5; i++) early |= Double.isFinite(quick.beforeReference(axonReading(c, deg), encReading(c, 4, deg), 0, i * 0.02));
        check(!early, "not before the steady run is complete");
        PairedTurretAngle.Tracker unplugged = new PairedTurretAngle.Tracker(c);
        boolean ref = false;
        for (int i = 0; i < 30; i++) ref |= Double.isFinite(unplugged.beforeReference(axonReading(c, deg), 0.0, 0, i * 0.02));
        check(!ref && !unplugged.warning().isEmpty(), "encoder reading 0 (unplugged): no reference, warning shown");
        PairedTurretAngle.Config off = cfg(4, 1, 1, 0.25, 0.6);
        off.enabled = false;
        PairedTurretAngle.Tracker o = new PairedTurretAngle.Tracker(off);
        boolean offRef = false;
        for (int i = 0; i < 30; i++) offRef |= Double.isFinite(o.beforeReference(axonReading(off, deg), encReading(off, 4, deg), 0, i * 0.02));
        check(!offRef && o.warning().isEmpty() && !o.check(10, 0.1, 0.1, 1), "OFF: never references, never warns, never stops the turret");
        PairedTurretAngle.Config unverified = cfg(4, 1, 1, 0.25, 0.6);
        unverified.verified = false;
        PairedTurretAngle.Tracker u = new PairedTurretAngle.Tracker(unverified);
        check(Double.isNaN(u.beforeReference(axonReading(c, deg), encReading(c, 4, deg), 0, 0)) && u.warning().contains("NOT VERIFIED"), "ON but not verified: falls back with a warning");

        // Running check after the reference.
        PairedTurretAngle.Tracker run = new PairedTurretAngle.Tracker(c);
        boolean stop = false;
        for (int i = 0; i < 50; i++) { double d = -100 + i * 4; stop |= run.check(d, axonReading(c, d), encReading(c, 4, d), i * 0.02); }
        check(!stop, "counted angle matches the pair across the travel: no stop");
        for (int i = 0; i < 3; i++) stop |= run.check(50, axonReading(c, 50), encReading(c, 4, 50) > 0.5 ? 0.02 : 0.9, 1 + i * 0.02);
        check(!stop, "a short glitch (mid-wrap reading) does not stop the turret");
        for (int i = 0; i < 30; i++) stop |= run.check(50, axonReading(c, 50 + 144), encReading(c, 4, 50 + 144) , 2 + i * 0.02);
        check(stop && run.faulted() && run.warning().contains("CHECK FAILED"), "counted angle 144 deg off the truth (miscount): turret stopped");
        run.manualCentre();
        check(!run.faulted() && !run.check(0, 0.5, 0.5, 5), "hand confirm: back to today's behaviour, pairing no longer stops the turret");
    }

    static void setupText() {
        TurretSetup s = new TurretSetup();
        check(!s.paired.enabled && !s.pairingOn() && s.paired.encRatio == 4.0 && s.axon.servoTurnsPerTurretTurn == 2.5, "defaults: pairing OFF, encoder 4, Axon 2.5");
        s.backend = TurretSetup.Backend.AXON_CR_ANALOG;
        s.paired.enabled = true; s.paired.verified = true; s.paired.encRatio = 3.98; s.paired.encSign = -1;
        s.paired.encVoltsMin = 0.004; s.paired.encVoltsMax = 0.997; s.paired.encZero = 0.42; s.axonZeroShaftFraction = 0.77;
        TurretSetup r = TurretSetup.fromText(s.toText());
        check(!r.pairingOn() && r.countsOnPairedEncoder(), "HexBore only (Dec 11): the turret counts on the HexBore itself, pairing is never on");
        check(r.paired.verified && r.paired.encRatio == 3.98 && r.paired.encSign == -1 && r.paired.encZero == 0.42
                && r.pairedEncoderName.equals("turretAbsEncoder") && r.malformed.isEmpty(), "pairing settings survive save/load");
        PairedTurretAngle.Config pc = r.pairedConfig();
        check(pc.axonRatio == 2.5 && pc.axonZero == 0.77 && pc.searchMinDeg == -135 && pc.searchMaxDeg == 135, "Axon values and search range come from the turret setup");
        r.backend = TurretSetup.Backend.AXON_CR_ANDYMARK;
        check(!r.pairingOn(), "pairing only for the Axon CR backend");
        TurretSetup old = TurretSetup.fromText("revision=2\nbackend=AXON_CR_ANALOG\naxon.ratio=2.5\n");
        check(!old.paired.enabled && old.paired.encSign == 0, "a file from before the pairing: pairing OFF");
    }

    static void calibrator() {
        Random rnd = new Random(11);
        PairedTurretAngle.Config truth = cfg(4, 1, -1, 0.35, 0.0);
        double trueV0 = 0.003, trueV1 = 0.996;
        double encZeroTrue = 0.58;
        PairedTurretAngle.Config c = new PairedTurretAngle.Config();
        c.axonRatio = 2.5; c.axonSign = 1; c.searchMinDeg = -135; c.searchMaxDeg = 135;
        PairingCalibrator cal = new PairingCalibrator(c);
        java.util.function.DoubleUnaryOperator volts = deg -> {
            double f = frac(encZeroTrue - 4 * deg / 360 + (rnd.nextDouble() * 2 - 1) * 0.5 / 360);
            return trueV0 + f * (trueV1 - trueV0);
        };
        check(cal.centre(axonReading(truth, 0), volts.applyAsDouble(0)).isEmpty(), "centre recorded");
        check(!cal.saveBand().isEmpty(), "band refused before two wraps");
        for (double d = 0; d <= 110; d += 0.5) cal.band(volts.applyAsDouble(d));
        check(cal.bandComplete() && cal.saveBand().isEmpty(), "band after jogging 110 deg: " + cal.describeBand());
        check(Math.abs(c.encZero - encZeroTrue) < 0.01, "encoder centre reading from the stored centre voltage (" + c.encZero + ")");
        for (double d = 110; d >= 0; d -= 0.5) cal.track(volts.applyAsDouble(d));
        check(cal.ratioStart(0).isEmpty(), "ratio start");
        check(!cal.ratioFinish(30).isEmpty(), "ratio refused after only 30 deg");
        for (double d = 0; d <= 90; d += 0.5) cal.track(volts.applyAsDouble(d));
        check(cal.ratioFinish(90).isEmpty() && Math.abs(c.encRatio - 4) < 0.03 && c.encSign == -1, "ratio 4 and opposite direction measured (" + c.encRatio + ")");
        c.axonZero = truth.axonZero;
        c.encRatio = 4;   // as if fine-tuned with the gear teeth
        cal.verifyReset();
        for (double d = 90; d >= -110; d -= 1) cal.verify(d, axonReading(truth, d), volts.applyAsDouble(d));
        check(cal.verifyFinish().isEmpty() && c.verified, "verify pass across 200 deg: " + cal.verifyStatus());
        c.encZero = frac(c.encZero + 0.1);
        c.verified = false;
        cal.verifyReset();
        for (double d = -110; d <= 110; d += 1) cal.verify(d, axonReading(truth, d), volts.applyAsDouble(d));
        check(!cal.verifyFinish().isEmpty() && !c.verified, "wrong encoder zero: verify fails (" + cal.verifyStatus() + ")");
    }

    /** The numbers for the report: which encoder ratios work with the 2.5:1 Axon over 280 deg (4 deg tolerance needs 14+). */
    static void ratioTable() {
        StringBuilder b = new StringBuilder("encoder ratio -> closest wrong fit (turret deg):");
        double[] ratios = {1, 1.5, 2, 3, 3.5, 3.75, 4, 4.5, 5, 6, 7.5};
        for (double r : ratios) b.append(String.format(java.util.Locale.US, " %.2f:%.0f", r, Math.min(999, PairedTurretAngle.minSeparationDeg(2.5, r, 280))));
        System.out.println(b);
        check(PairedTurretAngle.minSeparationDeg(2.5, 4, 280) >= 14 && PairedTurretAngle.minSeparationDeg(2.5, 3, 280) >= 14, "4 and 3 both work");
    }
}
