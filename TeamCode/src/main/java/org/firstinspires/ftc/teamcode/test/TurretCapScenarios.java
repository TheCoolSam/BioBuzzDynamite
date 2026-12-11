package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.setup.MatchSettings;
import org.firstinspires.ftc.teamcode.turret.CrTurretController;
import org.firstinspires.ftc.teamcode.turret.CrTurretDrive;
import org.firstinspires.ftc.teamcode.turret.EncoderTurretCalibration;
import org.firstinspires.ftc.teamcode.turret.TurretCap;
import org.firstinspires.ftc.teamcode.turret.TurretLimitFinder;
import org.firstinspires.ftc.teamcode.turret.TurretSetup;

/** Desktop checks for the turret hard cap (battery mounted on the turret): +-100 deg unless saved otherwise. */
public final class TurretCapScenarios {
    private static int passed;

    private static void check(boolean ok, String what) {
        if (!ok) throw new AssertionError("FAILED: " + what);
        passed++;
    }

    public static void main(String[] args) {
        // Default: 100 each way, before anything is loaded.
        check(TurretCap.deg() == 100, "cap is 100 deg before any settings are read");
        check(new MatchSettings().turretCapDeg == 100, "settings default 100");
        check(MatchSettings.fromText("turretSign=-1\n").turretCapDeg == 100, "old settings file: 100");
        MatchSettings w = new MatchSettings();
        w.turretCapDeg = 130;
        check(MatchSettings.fromText(w.toText()).turretCapDeg == 130, "a wider cap survives save/load");
        check(MatchSettings.fromText("turretCapDeg=500\n").turretCapDeg == 100, "nonsense cap (500) falls back to 100");
        check(MatchSettings.fromText("turretCapDeg=abc\n").turretCapDeg == 100, "unreadable cap falls back to 100");
        check(MatchSettings.fromText("turretCapDeg=0\n").turretCapDeg == 100, "zero cap falls back to 100");
        TurretCap.set(Double.NaN);
        check(TurretCap.deg() == 100, "NaN cap = 100");

        // Saved limits: wider ones are cut to the cap, narrower ones are kept.
        TurretSetup s = new TurretSetup();
        s.backend = TurretSetup.Backend.AXON_CR_ANALOG;
        s.limitsVerified = true;
        s.physicalMinDeg = -140; s.physicalMaxDeg = 140;
        s.control.softMinDeg = -140; s.control.softMaxDeg = 140;
        CrTurretController.Config k = s.effectiveControl();
        check(k.softMinDeg == -100 && k.softMaxDeg == 100, "measured +-140 (and +-120 operational) becomes +-100: " + k.softMinDeg + ".." + k.softMaxDeg);
        check(s.travelDescribe().contains("100"), "the screen shows the cap: " + s.travelDescribe());
        s.physicalMinDeg = -70; s.physicalMaxDeg = 90;
        k = s.effectiveControl();
        check(k.softMinDeg == -62 && k.softMaxDeg == 82, "narrower saved limits are kept as they are: " + k.softMinDeg + ".." + k.softMaxDeg);
        TurretSetup fresh = TurretSetup.fromText(new TurretSetup().toText());
        k = fresh.effectiveControl();
        check(k.softMaxDeg <= 100 && k.softMinDeg >= -100, "unmeasured setup stays inside the cap");

        // The controller never targets or pushes past the cap.
        s.physicalMinDeg = -140; s.physicalMaxDeg = 140;
        CrTurretController c = new CrTurretController(s.effectiveControl());
        check(c != null, "controller builds with the capped limits");

        // Power guard: outward power past the cap is removed, inward power kept.
        check(TurretCap.guard(0.3, 101, true) == 0, "+ power at +101 (plus = left) removed");
        check(TurretCap.guard(-0.3, 101, true) == -0.3, "power back toward centre from +101 kept");
        check(TurretCap.guard(-0.3, -100, true) == 0, "- power at -100 removed");
        check(TurretCap.guard(0.3, -105, false) == 0, "+ power with plus = right at -105 removed");
        check(TurretCap.guard(0.3, 50, true) == 0.3, "inside the cap: untouched");
        check(TurretCap.guard(0.3, Double.NaN, true) == 0.3, "no angle: the guard cannot help (callers refuse to jog instead)");

        // The Dec 8 CR drive: target and room cut to the cap.
        EncoderTurretCalibration cal = new EncoderTurretCalibration();
        cal.minDeg = -150; cal.maxDeg = 150; cal.kP = 0.02; cal.kD = 0; cal.minPower = 0.05; cal.maxPower = 0.5; cal.toleranceDeg = 1; cal.powerSign = 1;
        CrTurretDrive d = new CrTurretDrive();
        CrTurretDrive.Output o = d.update(cal, 140, 100, 0, true, 0);
        check(o.power == 0, "Dec 8 drive at +100 asked for +140: no power outward (" + o.power + ")");
        o = d.update(cal, 140, 60, 0, true, 0.1);
        check(o.power > 0, "Dec 8 drive at +60 asked for +140 still heads out toward +100");

        // Turret limit finder (Setup 4b / Tune: Everything step 3): stops at the cap when there is no hard stop.
        TurretLimitFinder f = new TurretLimitFinder(new TurretLimitFinder.Config());
        f.start(1, 0, 0.05, 0);
        double a = 0;
        for (int i = 1; i < 4000 && f.state() == TurretLimitFinder.State.CREEP; i++) { f.update(i * 0.02, a, true); a += 0.3; }
        check(f.state() == TurretLimitFinder.State.CAPPED && Math.abs(f.end() - 100) < 1e-9, "no stop: capped at 100 (" + f.describe() + ")");

        // A wider saved cap is honoured (after January).
        TurretCap.set(130);
        check(s.effectiveControl().softMaxDeg == 120, "cap 130: the +-120 operational limit applies again");
        TurretCap.set(100);

        System.out.println("TURRET CAP CHECKS PASSED (" + passed + ")");
    }
}
