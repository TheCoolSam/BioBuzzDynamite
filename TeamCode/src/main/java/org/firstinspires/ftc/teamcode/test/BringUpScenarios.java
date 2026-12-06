package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.scoring.BallColorClassifier;
import org.firstinspires.ftc.teamcode.scoring.CalibratedShotTable;
import org.firstinspires.ftc.teamcode.scoring.ColorEntryTracker;
import org.firstinspires.ftc.teamcode.scoring.CommandedServoModel;
import org.firstinspires.ftc.teamcode.scoring.LauncherGeometry;
import org.firstinspires.ftc.teamcode.scoring.LauncherSetup;
import org.firstinspires.ftc.teamcode.scoring.ShotCalibrationCsv;
import org.firstinspires.ftc.teamcode.scoring.ShotDetector;
import org.firstinspires.ftc.teamcode.scoring.ShotMapSearch;

import java.io.StringReader;
import java.util.ArrayList;
import java.util.List;

/** Desktop checks for the bring-up tools: colour teach/classify, ball entry, shot detection, servo model, shot map. */
public final class BringUpScenarios {
    private static int passed;

    private static void check(boolean ok, String what) {
        if (!ok) throw new AssertionError("FAILED: " + what);
        passed++;
    }

    private static void near(double a, double b, double tol, String what) {
        check(Math.abs(a - b) <= tol, what + " (" + a + " vs " + b + ")");
    }

    private static void rejects(Runnable r, String what) {
        try { r.run(); } catch (RuntimeException expected) { passed++; return; }
        throw new AssertionError("FAILED (should reject): " + what);
    }

    private static BallColorClassifier.Sample s(double r, double g, double b, double d) { return new BallColorClassifier.Sample(r, g, b, d); }

    public static void main(String[] args) throws Exception {
        colour();
        entry();
        detector();
        servoModel();
        setupMaps();
        shotMap();
        turretTurns();
        turretTravel();
        shotTable();
        movingLead();
        System.out.println("BRING-UP CHECKS PASSED (" + passed + ")");
    }

    private static void shotTable() {
        org.firstinspires.ftc.teamcode.scoring.ShotTable t = new org.firstinspires.ftc.teamcode.scoring.ShotTable();
        check(t.at(BallType.POLLEN, 50) == null, "no shots saved: none invented");
        t.put(BallType.POLLEN, 40, 2000, 0.2);
        t.put(BallType.POLLEN, 80, 3000, 0.4);
        near(t.at(BallType.POLLEN, 60)[0], 2500, 1e-9, "speed blended between distances");
        near(t.at(BallType.POLLEN, 60)[1], 0.3, 1e-9, "hood blended between distances");
        near(t.at(BallType.POLLEN, 10)[0], 2000, 1e-9, "closer than the nearest: nearest");
        near(t.at(BallType.POLLEN, 200)[0], 3000, 1e-9, "past the farthest: farthest");
        check(t.at(BallType.NECTAR, 60) == null, "balls are separate");
        check(t.at(BallType.POLLEN, Double.NaN) == null, "no distance, no shot");
        t.put(BallType.POLLEN, 42, 2100, 0.2);
        check(t.size(BallType.POLLEN) == 2, "same spot replaces");
        org.firstinspires.ftc.teamcode.scoring.ShotTable back = org.firstinspires.ftc.teamcode.scoring.ShotTable.fromText("junk\nPOLLEN,x,1,2\n" + t.toText());
        near(back.at(BallType.POLLEN, 42)[0], 2100, 1e-9, "survives save and load, bad lines skipped");
        rejects(() -> t.put(BallType.POLLEN, Double.NaN, 2000, 0.2), "no distance is refused");
    }

    private static void movingLead() {
        near(org.firstinspires.ftc.teamcode.scoring.MovingLead.of(0, 0, 30, 1).leftDeg, 0, 1e-9, "standing still: no lead");
        check(org.firstinspires.ftc.teamcode.scoring.MovingLead.of(0, -40, 0, 1).leftDeg > 5, "driving right: aim left");
        check(org.firstinspires.ftc.teamcode.scoring.MovingLead.of(40, 0, 0, 1).rangeScale < 1, "driving at the target: softer shot");
        check(org.firstinspires.ftc.teamcode.scoring.MovingLead.of(40, 0, 90, 1).leftDeg < -5, "turret right, driving forward: aim right");
        near(org.firstinspires.ftc.teamcode.scoring.MovingLead.of(40, 40, 0, 0).leftDeg, 0, 1e-9, "scale 0 turns it off");
        near(org.firstinspires.ftc.teamcode.scoring.MovingLead.of(Double.NaN, 0, 0, 1).leftDeg, 0, 1e-9, "bad speed: no lead");
    }

    private static void turretTravel() {
        org.firstinspires.ftc.teamcode.turret.TurretTravel t = new org.firstinspires.ftc.teamcode.turret.TurretTravel(105);
        near(t.step(60, 0.05), 60, 1e-9, "free to move near the mark");
        near(t.angleDeg(), 3, 1e-9, "adds up the move");
        for (int i = 0; i < 100; i++) t.step(60, 0.05);
        near(t.angleDeg(), 105, 1e-9, "stops at the right limit");
        near(t.step(60, 0.05), 0, 1e-9, "no further right");
        check(t.step(-60, 0.05) < 0, "can always come back");
        near(t.step(Double.NaN, 0.05), 0, 1e-9, "bad input does not move it");
        t.zero();
        near(t.angleDeg(), 0, 1e-9, "re-zeroed on the mark");
    }

    private static void turretTurns() {
        org.firstinspires.ftc.teamcode.turret.MultiTurnServoFeedback f = new org.firstinspires.ftc.teamcode.turret.MultiTurnServoFeedback(4.0, 0.3);
        near(f.update(0.70), 0.0, 1e-12, "first reading (turret centred at INIT) is turret zero");
        // Turn the servo forward 1.5 turns in 10-degree steps, through the 1 -> 0 wrap twice.
        double s = 0.70, t = 0;
        for (int i = 0; i < 54; i++) { s += 10.0 / 360; t = f.update(s - Math.floor(s)); }
        near(f.servoTurns(), 1.5, 1e-9, "counts servo turns through the wrap");
        near(t, 1.5 / 4, 1e-9, "turret = servo turns / 4");
        for (int i = 0; i < 108; i++) { s -= 10.0 / 360; t = f.update(s - Math.floor(s)); }
        near(f.servoTurns(), -1.5, 1e-9, "counts backwards too");
        near(t, 1 - 1.5 / 4, 1e-9, "negative turret angle wraps to just under one turn");
        check(Double.isNaN(f.update(((s + 0.45) % 1 + 1) % 1)) && !f.fault().isEmpty(), "a jump of almost half a servo turn latches a fault");
        check(Double.isNaN(f.update(s - Math.floor(s))), "stays faulted until re-INIT");
        org.firstinspires.ftc.teamcode.turret.MultiTurnServoFeedback g = new org.firstinspires.ftc.teamcode.turret.MultiTurnServoFeedback(4.0, 0.3);
        g.update(0.5);
        check(Double.isNaN(g.update(Double.NaN)) && !g.fault().isEmpty(), "a missing reading latches a fault");
        rejects(() -> new org.firstinspires.ftc.teamcode.turret.MultiTurnServoFeedback(4.0, 0.5), "a max step of half a turn is ambiguous and refused");
    }

    private static void colour() {
        BallColorClassifier.Teacher t = new BallColorClassifier.Teacher();
        for (int i = 0; i < 5; i++) t.addEmpty(80 + i);
        // Yellow pollen: lots of red and green. Red and blue nectar.
        for (int i = 0; i < 4; i++) {
            t.add("pollen", BallType.POLLEN, s(0.40 + 0.01 * i, 0.42, 0.10, 9 + i));
            t.add("nectar red", BallType.NECTAR, s(0.50, 0.15 + 0.01 * i, 0.12, 8 + i));
            t.add("nectar blue", BallType.NECTAR, s(0.10, 0.20, 0.55 + 0.01 * i, 10 + i));
        }
        BallColorClassifier c = t.build();
        near(c.presentBelowMm(), (82 + 13) / 2.0, 1e-9, "presence threshold halfway between typical empty and farthest ball");
        t.addEmpty(11);
        t.add("pollen", BallType.POLLEN, s(0.2, 0.2, 0.2, 81));
        BallColorClassifier odd = t.build();
        check(odd.presentBelowMm() > 40 && odd.classify(s(0.41, 0.43, 0.10, 10)) == BallType.POLLEN, "one missed ball and one odd empty reading do not spoil the teaching");
        check(c.classify(s(0.41, 0.43, 0.10, 10)) == BallType.POLLEN, "yellow reads pollen");
        check(c.classify(s(0.52, 0.16, 0.12, 10)) == BallType.NECTAR, "red reads nectar");
        check(c.classify(s(0.10, 0.21, 0.56, 10)) == BallType.NECTAR, "blue reads nectar");
        check(c.classify(s(0.41, 0.43, 0.10, 85)) == null, "nothing classified with no ball present");
        check(c.classify(s(0.30, 0.30, 0.30, 10)) == null, "grey (between classes) is unknown, not guessed");
        check(c.classify(s(0.82, 0.86, 0.20, 10)) == BallType.POLLEN, "brighter pollen (closer) still pollen: chroma only");
        BallColorClassifier back = BallColorClassifier.fromText(c.toText());
        check(back.classify(s(0.52, 0.16, 0.12, 10)) == BallType.NECTAR, "saved and reloaded classifier works");
        near(back.presentBelowMm(), c.presentBelowMm(), 1e-3, "threshold survives save/load");

        BallColorClassifier.Teacher bad = new BallColorClassifier.Teacher();
        for (int i = 0; i < 3; i++) { bad.addEmpty(12); bad.add("pollen", BallType.POLLEN, s(0.4, 0.42, 0.1, 10)); bad.add("nectar", BallType.NECTAR, s(0.5, 0.15, 0.12, 10)); }
        rejects(bad::build, "empty reading not farther than the balls is refused");
        BallColorClassifier.Teacher alike = new BallColorClassifier.Teacher();
        for (int i = 0; i < 3; i++) { alike.addEmpty(80); alike.add("pollen", BallType.POLLEN, s(0.4, 0.42, 0.1, 10)); alike.add("nectar", BallType.NECTAR, s(0.405, 0.42, 0.1, 10)); }
        rejects(alike::build, "pollen and nectar that look the same are refused");
        BallColorClassifier.Teacher one = new BallColorClassifier.Teacher();
        one.addEmpty(80);
        for (int i = 0; i < 3; i++) one.add("pollen", BallType.POLLEN, s(0.4, 0.42, 0.1, 10));
        rejects(one::build, "teaching only pollen is refused");
    }

    private static void entry() {
        ColorEntryTracker t = ColorEntryTracker.defaults();
        double now = 0;
        t.update(now, false, null);
        check(!t.entry(), "nothing before a ball");
        t.update(now += 0.01, true, BallType.NECTAR);
        t.update(now += 0.01, true, BallType.NECTAR);
        check(!t.entry(), "not decided on two readings");
        t.update(now += 0.01, true, BallType.POLLEN);
        t.update(now += 0.01, true, BallType.NECTAR);
        check(t.entry() && t.type() == BallType.NECTAR, "majority of 3 nectar votes decides nectar");
        check(t.count() == 1, "one ball counted");
        t.update(now += 0.01, true, BallType.POLLEN);
        check(t.type() == BallType.NECTAR, "decision sticks while the same ball is there");
        t.update(now += 0.01, false, null);
        check(t.entry(), "a one-loop gap does not end the ball");
        t.update(now += 0.01, true, null);
        check(t.count() == 1, "flicker inside the same ball is not a second ball");
        t.update(now += 0.01, false, null);
        t.update(now += 0.1, false, null);
        check(!t.entry(), "ball gone after the clear time");
        for (int i = 0; i < 50; i++) t.update(now += 0.01, true, null);
        check(t.entry() && t.type() == null, "unrecognised ball still reported (type unknown) after the decide timeout");
        check(t.count() == 2, "second ball counted");
    }

    private static void detector() {
        ShotDetector d = ShotDetector.defaults();
        double now = 0;
        d.update(now, false, 3000, 3000);
        d.update(now += 0.02, true, 2990, 3000);
        check(d.armed(), "arms when feeding starts at speed");
        d.update(now += 0.02, true, 2980, 3000);
        check(!d.exit(), "small wobble is not a shot");
        d.update(now += 0.08, true, 2800, 3000);
        check(d.exit() && d.shots() == 1, "4 % dip after feeding = shot");
        near(d.lastReleaseDelaySec(), 0.10, 1e-9, "release delay from feed start to dip");
        d.update(now += 0.2, false, 2900, 3000);
        check(!d.exit(), "exit is a short pulse");
        ShotDetector cold = ShotDetector.defaults();
        cold.update(0, true, 1500, 3000);
        check(!cold.armed(), "does not arm when the flywheel is far below speed");
        ShotDetector miss = ShotDetector.defaults();
        miss.update(0, true, 3000, 3000);
        miss.update(1.0, true, 3000, 3000);
        check(!miss.armed() && miss.shots() == 0, "no dip in the window: disarms without a shot");
    }

    private static void servoModel() {
        CommandedServoModel m = new CommandedServoModel(2.0);
        check(Double.isNaN(m.position()), "unknown before the first command");
        m.command(0.3); m.update(0);
        near(m.position(), 0.3, 1e-12, "first command: assume it is there");
        m.command(0.7); m.update(0.1);
        near(m.position(), 0.5, 1e-12, "moves at 2 units/s");
        check(!m.arrived() && m.velocity() > 0, "still moving");
        m.update(0.3);
        check(m.arrived() && m.velocity() == 0, "arrives and stops");
    }

    private static void setupMaps() {
        LauncherSetup s = new LauncherSetup(0.80, 0.20, 0.30, 0.70);
        near(s.pitchServo().map(0.0), 0.80, 1e-9, "pitch 0 at the measured hood stop");
        near(s.pitchServo().map(Math.toRadians(-55)), 0.20, 1e-9, "pitch -55 at the other stop");
        near(s.pitchDegForServo(0.50), -27.5, 1e-6, "hood halfway = -27.5 deg");
        near(s.gapMmForServo(0.30), LauncherSetup.GAP_CLOSED_MM, 1e-9, "closed compression = closed gap");
        near(s.gapServo().map(s.gapMmForServo(0.55)), 0.55, 1e-9, "gap map round-trips");
        LauncherGeometry g = s.geometry();
        check(g.at(Math.toRadians(-20), 80) != null, "geometry covers the whole hood/compression range");
        LauncherSetup back = LauncherSetup.fromText(s.toText());
        near(back.hoodAtMin, 0.20, 1e-6, "setup survives save/load");
        rejects(() -> new LauncherSetup(0.5, 0.52, 0.3, 0.7), "hood stops measured on top of each other are refused");
    }

    private static void shotMap() throws Exception {
        // Hidden truth: the shot scores at -30 deg; a larger pitch number makes the shot go higher.
        double truth = -30;
        ShotMapSearch search = new ShotMapSearch(-10);
        int shots = 0;
        while (shots < 20) {
            double p = search.pitchDeg();
            ShotMapSearch.Call call = Math.abs(p - truth) <= 1.0 ? ShotMapSearch.Call.GOOD : (p > truth ? ShotMapSearch.Call.HIGH : ShotMapSearch.Call.LOW);
            shots++;
            if (search.call(call)) break;
        }
        check(shots <= 8, "finds the scoring pitch in at most 8 shots (took " + shots + ")");
        near(search.pitchDeg(), truth, 1.0, "converges on the scoring pitch");

        // Same thing when the guessed hood direction is wrong (a larger pitch number lowers the shot).
        ShotMapSearch rev = new ShotMapSearch(-10);
        shots = 0;
        while (shots < 30) {
            double p = rev.pitchDeg();
            ShotMapSearch.Call call = Math.abs(p - truth) <= 1.0 ? ShotMapSearch.Call.GOOD : (p > truth ? ShotMapSearch.Call.LOW : ShotMapSearch.Call.HIGH);
            shots++;
            if (rev.call(call)) break;
        }
        check(shots <= 14, "recovers from the wrong direction guess (took " + shots + ")");
        near(rev.pitchDeg(), truth, 1.0, "still converges");

        LauncherSetup setup = new LauncherSetup(0.80, 0.20, 0.30, 0.70);
        double pollenGap = setup.gapMmForServo(0.35), nectarGap = setup.gapMmForServo(0.60);
        List<ShotMapSearch.Point> pollen = new ArrayList<ShotMapSearch.Point>(), nectar = new ArrayList<ShotMapSearch.Point>();
        ShotMapSearch.addOrReplace(pollen, new ShotMapSearch.Point(36, 3000, -35, pollenGap, 0.12, 0.03));
        ShotMapSearch.addOrReplace(pollen, new ShotMapSearch.Point(72, 3300, -28, pollenGap, 0.12, 0.03));
        ShotMapSearch.addOrReplace(pollen, new ShotMapSearch.Point(73, 3350, -27, pollenGap, 0.11, 0.03));
        check(pollen.size() == 2, "re-measuring a distance replaces it");
        ShotMapSearch.addOrReplace(nectar, new ShotMapSearch.Point(36, 3200, -36, nectarGap, 0.13, 0.03));
        ShotMapSearch.addOrReplace(nectar, new ShotMapSearch.Point(96, 3600, -25, nectarGap, 0.13, 0.03));
        String pc = ShotMapSearch.csv(pollen, 2.83, 0.5, 35, 2, 0.25, 80, 0.1);
        String nc = ShotMapSearch.csv(nectar, 2.83, 0.5, 35, 2, 0.25, 80, 0.1);
        CalibratedShotTable table = ShotCalibrationCsv.load(new StringReader(pc), new StringReader(nc), setup.geometry());
        check(table.points().size() == 4, "wizard CSVs load into the competition shot table");
        check(ShotMapSearch.parse(pc).size() == 2, "saved CSV reads back for the next session");
        double f = ShotMapSearch.flightSec(72, 3300, -28, 2.83, 0.5);
        check(f > 0.1 && f < 2.0, "flight time estimate is sane (" + f + " s)");
    }
}
