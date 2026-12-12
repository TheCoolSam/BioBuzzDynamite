package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.setup.DriveDirectionCheck;

import java.util.HashMap;
import java.util.Map;

/** Tune: Everything step 2: wheel directions from the driver's answers, and config swaps. */
public final class DriveDirectionScenarios {
    private static int passed;

    private static void check(boolean ok, String what) {
        if (!ok) throw new AssertionError("FAILED: " + what);
        passed++;
    }

    public static void main(String[] args) {
        allRight();
        flips();
        swap();
        restart();
        keys();
        System.out.println("DRIVE DIRECTION CHECKS PASSED (" + passed + ")");
    }

    private static DriveDirectionCheck.Answer F = DriveDirectionCheck.Answer.FORWARD, B = DriveDirectionCheck.Answer.BACKWARD;

    private static void allRight() {
        DriveDirectionCheck c = new DriveDirectionCheck(new boolean[]{true, true, false, false});
        for (int i = 0; i < 4; i++) { check(c.current() == i, "wheels in order " + i); c.answer(F); }
        check(c.finished() && c.canSave(), "all forward: can save");
        check(c.reversed(0) && c.reversed(1) && !c.reversed(2) && !c.reversed(3), "all forward: saved directions kept");
        check(c.changes().startsWith("no change"), "all forward: no change reported");
    }

    private static void flips() {
        DriveDirectionCheck c = new DriveDirectionCheck(new boolean[]{true, true, false, false});
        c.answer(F); c.answer(B); c.answer(B); c.answer(F);
        check(c.canSave(), "flips: can save");
        check(c.reversed(0) && !c.reversed(1) && c.reversed(2) && !c.reversed(3), "backward answers flip only those wheels");
        check(c.changes().contains("BACK LEFT") && c.changes().contains("FRONT RIGHT") && !c.changes().contains("FRONT LEFT,"), "changes names the flipped wheels");
    }

    private static void swap() {
        DriveDirectionCheck c = new DriveDirectionCheck(new boolean[]{false, false, false, false});
        c.otherWheel(3);           // 'frontLeft' made the back right wheel spin
        c.answer(F); c.answer(F); c.answer(F);
        check(c.finished(), "swap: every wheel answered");
        check(c.configSwapped() && !c.canSave(), "a config swap blocks saving");
        String r = c.swapReport();
        check(r.contains("'frontLeft'") && r.contains("'backRight'") && r.contains("BACK RIGHT"), "swap report says which names to swap: " + r);
    }

    private static void restart() {
        DriveDirectionCheck c = new DriveDirectionCheck(new boolean[]{false, false, false, false});
        c.answer(B); c.answer(F); c.answer(F); c.answer(F);
        c.restart();
        check(c.current() == 0 && !c.canSave(), "restart asks every wheel again");
        check(c.reversed(0), "restart keeps the directions found so far");
        c.answer(F); c.answer(F); c.answer(F); c.answer(F);
        check(c.canSave() && c.reversed(0), "after restart all forward: saves the flipped front left");
    }

    private static void keys() {
        DriveDirectionCheck c = new DriveDirectionCheck(new boolean[]{true, false, true, false});
        for (int i = 0; i < 4; i++) c.answer(F);
        Map<String, String> m = new HashMap<String, String>();
        m.put("PARK_FORWARD_IN", "2.0");
        c.putInto(m);
        check("true".equals(m.get("REVERSE_FRONT_LEFT")) && "false".equals(m.get("REVERSE_BACK_LEFT"))
                && "true".equals(m.get("REVERSE_FRONT_RIGHT")) && "false".equals(m.get("REVERSE_BACK_RIGHT")), "saved under the DriveDirections keys");
        check("2.0".equals(m.get("PARK_FORWARD_IN")), "other auto settings kept");
        check(DriveDirectionCheck.NAMES[0].equals("frontLeft") && DriveDirectionCheck.NAMES[3].equals("backRight"), "names match the config");
    }
}
