package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.auto.SimpleAutoPlan;
import org.firstinspires.ftc.teamcode.auto.SimpleAutoRunner;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer;

import java.util.List;

/**
 * The autos' SHOOT step driven by the shared {@link ScoringSequencer} (as in BioBuzzSimpleAuto's velocity mode),
 * against the SIMULATED ball path and flywheel of {@link Phase2ScoringScenarios.Sim}. Wiring is the OpMode's: the
 * sequencer sees last loop's runner command, the runner is told the releases before its update.
 */
public final class Phase2AutoScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    public static void main(String[] args) {
        allReady();
        neverAimed();
        compressionUncalibrated();
        jamSkipsAndParks();
        System.out.println("PHASE 2 AUTO CHECKS PASSED (" + passed + ")");
    }

    static final class Run {
        int released, feedWhileNotShooting, feedWhenAimBad;
        boolean finished, parked;
        double finishSec, lastShotSec = -1;
        String event = "";
    }

    static Run run(int shots, boolean aimOk, boolean compCal, boolean stuck) {
        SimpleAutoPlan.Config c = new SimpleAutoPlan.Config();
        c.route = 1; c.shots = shots;
        List<SimpleAutoPlan.Step> plan = SimpleAutoPlan.build(c);
        SimpleAutoRunner.Params p = new SimpleAutoRunner.Params();
        p.externalShooter = true;
        SimpleAutoRunner r = new SimpleAutoRunner(plan, p);
        Phase2ScoringScenarios.Sim s = new Phase2ScoringScenarios.Sim();
        s.staged = true; s.inTransfer = shots - 1; s.stuck = stuck;
        SimpleAutoRunner.Command last = new SimpleAutoRunner.Command();
        Run out = new Run();
        for (int i = 0; i < 1600 && !last.done; i++) {
            ScoringSequencer.Input in = new ScoringSequencer.Input();
            in.flywheelEnabled = last.flywheelOn; in.autoShoot = last.shootRequest; in.collect = last.intake;
            in.compCalibrated = compCal; in.compReady = compCal; in.hoodReady = true;
            in.aimOk = aimOk; in.aimWhy = aimOk ? "" : "HIVE orientation unknown";
            ScoringSequencer.Output o = s.step(in);
            boolean pushing = (s.feederFitted ? o.feeder : o.transfer) > 0 && o.state == ScoringSequencer.State.FEED_ONE_BALL;
            if (pushing && !last.shootRequest) out.feedWhileNotShooting++;
            if (pushing && !aimOk) out.feedWhenAimBad++;
            r.released(o.shotReleased ? 1 : 0, o.state == ScoringSequencer.State.FAULT);
            last = r.update(0.02, false);
            if (o.shotReleased) out.lastShotSec = r.elapsed();
            if (last.leg != null && last.leg.park) out.parked = true;
            if (!last.event.isEmpty()) out.event = last.event;
        }
        out.released = s.released;
        out.finished = last.done;
        out.finishSec = r.elapsed();
        return out;
    }

    static void allReady() {
        Run r = run(3, true, true, false);
        check(r.released == 3, "everything ready: all 3 preloads released (" + r.released + ")");
        check(r.finished && r.parked && r.finishSec < 30, "everything ready: parks and finishes (" + r.finishSec + " s)");
        check(r.feedWhileNotShooting == 0, "the feeder only pushes while the runner asks for shots");
        check(r.lastShotSec < 12, "shots done early enough to park (" + r.lastShotSec + " s)");
    }

    static void neverAimed() {
        Run r = run(3, false, true, false);
        check(r.released == 0 && r.feedWhenAimBad == 0, "no valid aim: nothing fed, nothing fired");
        check(r.finished && r.parked && r.finishSec < 30, "no valid aim: still parks");
        check(r.event.contains("skipped"), "no valid aim: skip is reported (" + r.event + ")");
    }

    static void compressionUncalibrated() {
        Run r = run(2, true, false, false);
        check(r.released == 0, "uncalibrated compression never counts as ready in auto");
        check(r.finished && r.parked, "uncalibrated compression: still parks");
    }

    static void jamSkipsAndParks() {
        Run r = run(3, true, true, true);
        check(r.released == 0, "jammed ball: no release counted");
        check(r.finished && r.parked && r.finishSec < 30, "jammed ball: gives up and parks (" + r.finishSec + " s, " + r.event + ")");
    }
}
