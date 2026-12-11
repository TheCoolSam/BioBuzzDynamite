package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.setup.TurretSystem;
import org.firstinspires.ftc.teamcode.turret.TurretSetup;
import org.firstinspires.ftc.teamcode.turret.feedback.AxonMultiTurnFeedback;
import org.firstinspires.ftc.teamcode.turret.feedback.TurretMeasurement;

import java.util.Random;

/**
 * Dec 11: the Axon 4th-wire port does not work, so the turret counts turns on the HexBore (about 4:1, a wrap every
 * 90 deg of turret). Desktop only, simulated sensor.
 */
public final class HexBoreTurretScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    public static void main(String[] args) {
        setupFile();
        counting();
        speedCheck();
        deadSensor();
        System.out.println("HEXBORE TURRET CHECKS PASSED (" + passed + ")");
    }

    /** HexBore volts (band 0.01..0.99 V) for a turret angle; z = reading at the centre mark. */
    static double volts(double turretDeg, double ratio, double z) {
        double t = z + turretDeg / 360 * ratio;
        t -= Math.floor(t);
        return 0.01 + 0.98 * t;
    }

    static AxonMultiTurnFeedback.Config hexBore() {
        AxonMultiTurnFeedback.Config c = new AxonMultiTurnFeedback.Config();
        c.servoTurnsPerTurretTurn = 4.0; c.voltsAtTurnStart = 0.01; c.voltsAtTurnEnd = 0.99; c.sign = 1;
        return c;
    }

    static void setupFile() {
        TurretSetup fresh = new TurretSetup();
        check(fresh.axonFeedbackName.equals("turretAbsEncoder") && fresh.countsOnPairedEncoder(), "new setup: the turret counts on the HexBore (turretAbsEncoder)");
        check(!fresh.axonFeedbackName.equals("turretFeedback"), "new setup: the Axon wire is never read");

        // A file measured on the Axon 4th wire: its sensor calibration must not be used for the HexBore.
        TurretSetup axon = new TurretSetup();
        axon.backend = TurretSetup.Backend.AXON_CR_ANALOG;
        axon.axonFeedbackName = "turretFeedback";
        axon.axon.voltsAtTurnStart = 0.05; axon.axon.voltsAtTurnEnd = 3.2; axon.axon.servoTurnsPerTurretTurn = 2.5; axon.axonZeroShaftFraction = 0.3;
        axon.neutralCalibrated = true; axon.directionVerified = true; axon.ratioVerified = true;
        axon.limitsVerified = true; axon.physicalMinDeg = -110; axon.physicalMaxDeg = 110; axon.control.neutral = 0.02;
        axon.paired.enabled = true; axon.paired.verified = true;
        TurretSetup r = TurretSetup.fromText(axon.toText());
        check(r.axonFeedbackName.equals("turretAbsEncoder"), "old Axon file: now reads the HexBore");
        check(!r.directionVerified && !r.ratioVerified && Double.isNaN(r.axon.voltsAtTurnStart) && Double.isNaN(r.axonZeroShaftFraction),
                "old Axon file: band, direction, centre and ratio must be measured again");
        check(!r.usable(), "old Axon file: turret stays OFF until Setup 4b is redone (never uses the Axon numbers on the HexBore)");
        check(r.neutralCalibrated && r.control.neutral == 0.02 && r.limitsVerified && r.physicalMaxDeg == 110, "old Axon file: servo neutral and limits are kept");
        check(!r.pairingOn() && !r.paired.enabled, "old Axon file: pairing OFF");
        TurretSetup noName = TurretSetup.fromText("revision=2\nbackend=AXON_CR_ANALOG\naxon.voltsStart=0.1\naxon.voltsEnd=3.1\ndirectionVerified=true\n");
        check(noName.axonFeedbackName.equals("turretAbsEncoder") && !noName.directionVerified && Double.isNaN(noName.axon.voltsAtTurnStart),
                "a file without the sensor name was measured on the Axon: reset too");

        // Measured on the HexBore (Setup 4b), saved, read back: kept as is.
        TurretSetup hb = new TurretSetup();
        hb.backend = TurretSetup.Backend.AXON_CR_ANALOG;
        hb.axon.voltsAtTurnStart = 0.01; hb.axon.voltsAtTurnEnd = 0.99; hb.axon.servoTurnsPerTurretTurn = 3.98; hb.axonZeroShaftFraction = 0.6;
        hb.neutralCalibrated = true; hb.directionVerified = true; hb.ratioVerified = true;
        TurretSetup back = TurretSetup.fromText(hb.toText());
        check(back.directionVerified && back.ratioVerified && back.axon.servoTurnsPerTurretTurn == 3.98 && back.axonZeroShaftFraction == 0.6 && back.usable(),
                "HexBore calibration survives save/load and is usable");
        check(back.describe().contains("HexBore"), "INIT text names the HexBore");
    }

    /** Centre confirmed at INIT, then a sweep to the cap and back: wraps every 90 deg are counted correctly. */
    static void counting() {
        AxonMultiTurnFeedback f = new AxonMultiTurnFeedback(hexBore());
        double t = 0, z = 0.37, worst = 0;
        f.update(volts(0, 4, z), t);
        check(f.referenceAt(0), "centre confirm at INIT");
        double[] path = {0, 100, -100, 37, 0};
        double a = 0;
        for (int k = 1; k < path.length; k++) {
            while (Math.abs(path[k] - a) > 1e-9) {
                a += Math.max(-4, Math.min(4, path[k] - a));   // 200 deg/s at 20 ms loops
                t += 0.02;
                TurretMeasurement m = f.update(volts(a, 4, z), t);
                check(m.usable(), "counting stays valid at " + a);
                worst = Math.max(worst, Math.abs(m.angleDeg - a));
            }
        }
        check(worst < 1e-6, "angle right through 4+ wraps each way (worst " + worst + " deg)");
        AxonMultiTurnFeedback cold = new AxonMultiTurnFeedback(hexBore());
        check(!cold.update(volts(90, 4, z), 0).usable(), "power-up without the centre confirm: NOT referenced (90 deg looks like 0)");
    }

    /** The jump check is scaled by the ratio: the same turret speed is allowed as with the Axon. */
    static void speedCheck() {
        AxonMultiTurnFeedback.Config axon = new AxonMultiTurnFeedback.Config();
        check(axon.maxSensorTurnsPerSec() == 2.0, "Axon (2.5:1): limit unchanged (2.0 turns/s)");
        AxonMultiTurnFeedback.Config c = hexBore();
        check(Math.abs(c.maxSensorTurnsPerSec() - 3.2) < 1e-9, "HexBore (4:1): limit scaled to 3.2 turns/s");
        for (double dt : new double[]{0.02, 0.03, 0.04}) {
            AxonMultiTurnFeedback f = new AxonMultiTurnFeedback(c);
            double t = 0, a = 0, z = 0.1;
            f.update(volts(0, 4, z), t);
            f.referenceAt(0);
            boolean ok = true;
            Random rnd = new Random(7);
            for (int i = 0; i < 60; i++) {
                a += 280 * dt * (i < 30 ? 1 : -1);   // 280 deg/s, near the controller's 300 deg/s
                t += dt;
                TurretMeasurement m = f.update(volts(a, 4, z) + rnd.nextGaussian() * 0.002, t);
                ok &= m.usable();
            }
            check(ok, String.format("fast turret (280 deg/s) at %.0f ms loops: no false jump fault", dt * 1000));
        }
        AxonMultiTurnFeedback f = new AxonMultiTurnFeedback(c);
        f.update(volts(0, 4, 0.1), 0);
        f.referenceAt(0);
        check(!f.update(volts(0, 4, 0.1), 0.2).usable(), "a 200 ms gap at 4:1 still loses the count (wrap could be missed): re-centre");
    }

    /** An unplugged or stuck HexBore while the turret is pushed: stopped in about 0.3 s. */
    static void deadSensor() {
        TurretSystem.FeedbackFreeze z = new TurretSystem.FeedbackFreeze();
        Random rnd = new Random(3);
        double stoppedAt = Double.NaN;
        for (int i = 0; i < 100 && Double.isNaN(stoppedAt); i++) {
            double reading = 12 + rnd.nextGaussian() * 0.5;   // jitter, no real movement
            if (z.update(reading, 0.4, i * 0.02)) stoppedAt = i * 0.02;
        }
        check(Double.isFinite(stoppedAt) && stoppedAt <= 0.4, "stuck/jittering sensor while pushed: turret stopped within 0.4 s (" + stoppedAt + ")");
        AxonMultiTurnFeedback f = new AxonMultiTurnFeedback(hexBore());
        f.update(volts(0, 4, 0.5), 0);
        f.referenceAt(0);
        check(!f.update(Double.NaN, 0.02).usable(), "HexBore missing from the config (no reading): turret not usable, stays off");
        check(!f.update(2.5, 0.04).usable(), "HexBore reading far outside its band (wire fault): not usable");
    }
}
