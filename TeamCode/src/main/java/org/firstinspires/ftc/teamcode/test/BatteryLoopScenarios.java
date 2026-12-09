package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.robot.HubBulkCache;
import org.firstinspires.ftc.teamcode.robot.LoopTimer;
import org.firstinspires.ftc.teamcode.setup.MatchSettings;

import java.util.ArrayList;
import java.util.List;

/** Desktop checks for the battery-compensation and hub-read settings and the loop timer. */
public final class BatteryLoopScenarios {
    private static int passed;

    private static void check(boolean ok, String what) {
        if (!ok) throw new AssertionError("FAILED: " + what);
        passed++;
    }

    public static void main(String[] args) {
        // Settings: an old file (no keys) keeps today's behaviour: compensation ON, one read per loop ON.
        MatchSettings none = MatchSettings.fromText(null);
        check(none.flywheelBatteryComp, "no file: flywheel battery compensation ON (as it always was)");
        check(none.manualBulkReads, "no file: one hub read per loop ON");
        MatchSettings old = MatchSettings.fromText("turretSign=-1\nmovingShots=false\n");
        check(old.flywheelBatteryComp && old.manualBulkReads, "file from before these keys: both ON");
        check(old.turretSign == -1, "other keys still load");
        MatchSettings off = new MatchSettings();
        off.flywheelBatteryComp = false;
        off.manualBulkReads = false;
        MatchSettings back = MatchSettings.fromText(off.toText());
        check(!back.flywheelBatteryComp, "compensation OFF survives save/load");
        check(!back.manualBulkReads, "AUTO hub reads survive save/load");
        MatchSettings on = MatchSettings.fromText(new MatchSettings().toText());
        check(on.flywheelBatteryComp && on.manualBulkReads, "defaults survive save/load");
        check(on.manualWrongWayDeg == 30, "wrong-way guard default unchanged");

        // MANUAL bulk cache: every hub set to MANUAL once, cleared exactly once per loop.
        final int[] manual = new int[2], clears = new int[2];
        List<HubBulkCache.Hub> hubs = new ArrayList<HubBulkCache.Hub>();
        for (int i = 0; i < 2; i++) {
            final int k = i;
            hubs.add(new HubBulkCache.Hub() {
                @Override public void setManual() { manual[k]++; }
                @Override public void clear() { clears[k]++; }
            });
        }
        HubBulkCache c = new HubBulkCache(hubs);
        boolean threw = false;
        try { c.beginLoop(); } catch (IllegalStateException e) { threw = true; }
        check(threw, "clearing before MANUAL is refused");
        c.enableManual();
        for (int i = 0; i < 5; i++) c.beginLoop();
        check(manual[0] == 1 && manual[1] == 1, "both hubs set to MANUAL once");
        check(clears[0] == 5 && clears[1] == 5 && c.clears() == 5, "one clear per hub per loop");

        // Loop timer.
        LoopTimer t = new LoopTimer();
        check(t.describe().equals("measuring"), "nothing before two ticks");
        t.tick(0);
        for (int i = 1; i <= 200; i++) t.tick(i * 0.020);
        check(Math.abs(t.averageMs() - 20) < 0.5, "steady 20 ms loops read as 20 ms (" + t.averageMs() + ")");
        t.tick(4.0 + 0.080);
        check(t.worstMs() > 79 && t.worstMs() < 81, "an 80 ms hiccup shows as the worst");
        check(t.averageMs() < 25, "one hiccup barely moves the average");
        for (int i = 0; i < 2000; i++) t.tick(4.08 + (i + 1) * 0.020);
        check(t.worstMs() < 30, "the worst case fades after a few seconds of good loops");
        t.tick(1000);
        check(t.worstMs() <= 1000, "a long pause counts as at most 1 s");

        System.out.println("BATTERY + LOOP CHECKS PASSED (" + passed + ")");
    }
}
