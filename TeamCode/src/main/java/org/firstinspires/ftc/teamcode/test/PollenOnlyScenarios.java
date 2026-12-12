package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.match.GameScope;
import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.scoring.BallColorClassifier;
import org.firstinspires.ftc.teamcode.setup.ConfigGuide;
import org.firstinspires.ftc.teamcode.turret.TurretSetup;

import java.util.HashSet;
import java.util.Set;

/** Dec 2026 event scope: pollen only, no moving shots, and the config list the Self-Check uses. */
public final class PollenOnlyScenarios {
    private static int passed;

    private static void check(boolean ok, String what) {
        if (!ok) throw new AssertionError("FAILED: " + what);
        passed++;
    }

    public static void main(String[] args) {
        scope();
        colourTeach();
        configList();
        System.out.println("POLLEN ONLY CHECKS PASSED (" + passed + ")");
    }

    private static void scope() {
        check(GameScope.POLLEN_ONLY, "this event is pollen only");
        check(!GameScope.MOVING_SHOTS_ALLOWED, "no shooting while moving this event");
    }

    private static void colourTeach() {
        BallColorClassifier.Teacher t = new BallColorClassifier.Teacher();
        for (int i = 0; i < 5; i++) t.addEmpty(80 + i * 0.2);
        t.add("pollen", BallType.POLLEN, new BallColorClassifier.Sample(0.30, 0.45, 0.10, 20));
        t.add("pollen", BallType.POLLEN, new BallColorClassifier.Sample(0.31, 0.44, 0.11, 22));
        t.add("pollen", BallType.POLLEN, new BallColorClassifier.Sample(0.29, 0.46, 0.10, 21));
        BallColorClassifier c = t.build(false);
        check(c.present(new BallColorClassifier.Sample(0.3, 0.45, 0.1, 21)), "pollen-only teach: a ball at the sensor is present");
        check(!c.present(new BallColorClassifier.Sample(0.1, 0.1, 0.1, 80)), "pollen-only teach: empty reads no ball");
        check(c.classify(new BallColorClassifier.Sample(0.30, 0.45, 0.10, 21)) == BallType.POLLEN, "pollen-only teach: pollen reads POLLEN");
        boolean threw = false;
        try { t.build(); } catch (IllegalStateException e) { threw = true; }
        check(threw, "the two-ball build still asks for nectar");
        BallColorClassifier.Teacher empty = new BallColorClassifier.Teacher();
        empty.addEmpty(80);
        threw = false;
        try { empty.build(false); } catch (IllegalStateException e) { threw = e.getMessage().contains("pollen"); }
        check(threw, "pollen-only build without pollen samples says to teach pollen");
    }

    private static void configList() {
        Set<String> names = new HashSet<String>();
        boolean pinionCr = false, encoder = false;
        for (ConfigGuide.Entry e : ConfigGuide.ALL) {
            check(!e.name.isEmpty() && names.add(e.name), "config name unique and not empty: " + e.name);
            check(!e.typeOnHub.isEmpty() && !e.where.isEmpty(), "config line says type and port: " + e.name);
            if (e.name.equals("pinion")) pinionCr = e.kind == ConfigGuide.Kind.CR_SERVO && e.typeOnHub.contains("Continuous Rotation");
            if (e.name.equals(TurretSetup.HEXBORE)) encoder = e.kind == ConfigGuide.Kind.ANALOG;
            check(ConfigGuide.fix(e).contains("'" + e.name + "'"), "fix text names the device: " + e.name);
        }
        check(pinionCr, "pinion is listed as a Continuous Rotation Servo");
        check(encoder, "the HexBore turret encoder is listed as an Analog Input");
        check(new TurretSetup().servoName.equals("pinion"), "the turret code looks for 'pinion'");
        for (String n : new String[]{"flywheel", "intake", "transfer", "hood", "compression", "frontLeft", "backLeft", "frontRight", "backRight",
                "colorSensor", "pinpoint", "limelight"})
            check(names.contains(n), "config list has " + n);
    }
}
