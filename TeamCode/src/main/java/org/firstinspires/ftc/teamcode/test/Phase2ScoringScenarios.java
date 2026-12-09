package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer.Input;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer.Output;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer.State;
import org.firstinspires.ftc.teamcode.scoring.ServoSettleEstimate;
import org.firstinspires.ftc.teamcode.scoring.ShotLog;

/**
 * The shared scoring state machine against a SIMULATED ball path and flywheel: balls travel the transfer to a stage
 * sensor, the feeder (or, without it, the transfer) pushes them into the wheel, which dips and recovers.
 */
public final class Phase2ScoringScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    public static void main(String[] args) {
        fullCycleWithFeeder();
        latchedIdentity();
        compressionInterlock();
        legacyNoFeeder();
        timeoutsAndFaults();
        evidence();
        helpers();
        System.out.println("PHASE 2 SCORING CHECKS PASSED (" + passed + ")");
    }

    /** Simulated robot: balls in the transfer, one at the stage, a flywheel. */
    static final class Sim {
        double t, rpm, target = 3000;
        int inTransfer;          // balls on the way
        double travel;           // progress of the front ball to the stage (s of transfer running)
        boolean staged;
        BallType stagedType = BallType.POLLEN;
        double feedProgress;     // s of feeder running with a staged ball
        boolean ballInWheel;
        double wheelBallLeft;
        boolean feederFitted = true, stuck;
        final ScoringSequencer seq = new ScoringSequencer(new ScoringSequencer.Config());
        Output out;
        int released;

        Output step(Input in) {
            t += 0.02;
            in.nowSec = t;
            in.rpm = rpm;
            in.targetRpm = target;
            in.feederFitted = feederFitted;
            in.stageSensor = true;
            in.ballAtStage = staged;
            in.sensedType = staged ? stagedType : null;
            if (Double.isNaN(in.batteryVolts)) in.batteryVolts = 12.5;
            out = seq.update(in);
            if (out.shotReleased) released++;
            // Transfer brings balls to the stage.
            if (out.transfer > 0 && !staged && inTransfer > 0) { travel += 0.02; if (travel >= 0.4) { staged = true; inTransfer--; travel = 0; } }
            if (out.transfer < 0) travel = Math.max(0, travel - 0.02);
            // Release: feeder (or transfer without a feeder) pushes the staged ball into the wheel.
            double push = feederFitted ? out.feeder : out.transfer;
            if (staged && push > 0 && !stuck) { feedProgress += 0.02; if (feedProgress >= 0.12) { staged = false; feedProgress = 0; ballInWheel = true; wheelBallLeft = 0.06; } }
            // Flywheel.
            double want = out.flywheelOn ? target : 0;
            rpm += (want - rpm) * 0.02 / 0.25;
            if (ballInWheel) { rpm -= 0.12 * rpm * 0.02 / 0.06; wheelBallLeft -= 0.02; if (wheelBallLeft <= 0) ballInWheel = false; }
            return out;
        }
    }

    static Input in(boolean collect, boolean shoot) {
        Input i = new Input();
        i.flywheelEnabled = true; i.collect = collect; i.autoShoot = shoot; i.compCalibrated = true; i.compReady = true; i.aimOk = true;
        return i;
    }

    static void fullCycleWithFeeder() {
        Sim s = new Sim();
        s.inTransfer = 3;
        boolean feederBeforeReady = false, transferWhileStaged = false;
        for (int i = 0; i < 40; i++) {
            Output o = s.step(in(true, false));
            if (o.feeder > 0) feederBeforeReady = true;
            if (s.staged && o.transfer > 0 && o.state != State.LOAD) transferWhileStaged = true;
        }
        check(s.out.state == State.PREPARE_SHOT && s.out.ball == BallType.POLLEN, "Feeder: collect -> staged -> identified POLLEN (" + s.out.state + ")");
        check(!feederBeforeReady, "Feeder: never runs while loading");
        check(!transferWhileStaged, "Feeder: transfer stops once a ball is staged");
        check(s.out.compressionShoot, "Compression: pollen staged -> squeeze setting");
        for (int i = 0; i < 200 && s.released < 3; i++) s.step(in(true, true));
        check(s.released == 3, "Feeder: three balls released one at a time (" + s.released + ")");
        check(s.seq.shotsReleased() == 3, "Feeder: count");
    }

    static void latchedIdentity() {
        Sim s = new Sim();
        s.inTransfer = 1;
        for (int i = 0; i < 40; i++) s.step(in(true, false));
        check(s.out.ball == BallType.POLLEN, "Identity: pollen latched");
        boolean changed = false, frozen = false;
        for (int i = 0; i < 40; i++) {
            Output o = s.step(in(false, true));
            if (o.state == State.FEED_ONE_BALL || o.state == State.CONFIRM_EXIT) {
                s.stagedType = BallType.NECTAR;          // sensor misreads while the ball moves
                if (o.ball != BallType.POLLEN || !o.compressionShoot) changed = true;
                if (o.freezeShotSettings) frozen = true;
            }
        }
        check(!changed, "Identity: colour flicker mid-feed changes nothing (type, compression)");
        check(frozen, "Identity: hood/rpm frozen while the ball goes in");
        check(s.released == 1, "Identity: shot completed");
    }

    static void compressionInterlock() {
        Sim s = new Sim();
        s.inTransfer = 1;
        for (int i = 0; i < 40; i++) s.step(in(true, false));
        Input un = in(false, true); un.compCalibrated = false; un.compReady = false;
        for (int i = 0; i < 60; i++) { Input x = in(false, true); x.compCalibrated = false; x.compReady = false; s.step(x); }
        check(s.released == 0 && s.out.waitingFor.contains("compression not calibrated"), "Compression: uncalibrated is NOT ready for an automatic shot");
        for (int i = 0; i < 60 && s.released == 0; i++) { Input x = in(false, false); x.manualShoot = true; x.compCalibrated = false; s.step(x); }
        check(s.released == 1, "Manual shot: fires with uncalibrated (undriven) compression, labelled MANUAL");
        Sim m = new Sim();
        m.inTransfer = 1;
        for (int i = 0; i < 40; i++) m.step(in(true, false));
        for (int i = 0; i < 60; i++) { Input x = in(false, true); x.compReady = false; m.step(x); }
        check(m.released == 0 && m.out.waitingFor.contains("compression moving"), "Compression: moving blocks the feed");
        for (int i = 0; i < 60; i++) { Input x = in(false, true); x.aimOk = false; x.aimWhy = "HIVE tipping"; m.step(x); }
        check(m.released == 0 && m.out.waitingFor.contains("tipping"), "Aim: targeting reason shown, no feed");
        for (int i = 0; i < 60 && m.released == 0; i++) { Input x = in(false, false); x.manualShoot = true; x.aimOk = false; m.step(x); }
        check(m.released == 1, "Manual: bypasses aim only");
        Sim e = new Sim();
        e.inTransfer = 1;
        for (int i = 0; i < 40; i++) e.step(in(true, false));
        for (int i = 0; i < 40; i++) { Input x = in(false, false); x.manualShoot = true; x.estop = true; e.step(x); }
        check(e.released == 0 && e.out.state == State.FAULT && !e.out.flywheelOn, "Manual: never bypasses the e-stop");
    }

    static void legacyNoFeeder() {
        Sim s = new Sim();
        s.feederFitted = false;
        s.staged = true;                    // preload sitting at the stage
        Input first = in(false, false);
        Output o = s.step(first);
        check(o.transfer < 0, "No feeder: transfer backs the preload off when the wheel starts");
        check(o.status.contains("transfer feeds"), "No feeder: reported");
        boolean early = false;
        for (int i = 0; i < 30; i++) { o = s.step(in(false, true)); if (o.transfer > 0 && s.rpm < 0.9 * s.target) early = true; }
        check(!early, "No feeder: never pushes the preload into a wheel below speed");
        for (int i = 0; i < 80 && s.released == 0; i++) s.step(in(false, true));
        check(s.released == 1, "No feeder: transfer releases it once ready");
    }

    static void timeoutsAndFaults() {
        Sim s = new Sim();
        s.inTransfer = 1;
        for (int i = 0; i < 40; i++) s.step(in(true, false));
        s.stuck = true;
        for (int i = 0; i < 120; i++) s.step(in(false, true));
        check(s.out.state == State.FAULT && s.out.feeder == 0, "Feeder timeout: ball never left -> FAULT, feeder off (no endless feed)");
        s.step(in(false, false));
        check(s.out.state != State.FAULT, "Fault clears when shoot is released");
        Sim n = new Sim();
        n.inTransfer = 1;
        for (int i = 0; i < 40; i++) n.step(in(true, false));
        for (int i = 0; i < 400; i++) { Input x = in(false, true); n.target = 3000; n.step(x); n.rpm = Double.NaN; }
        check(n.out.state == State.FAULT, "No rpm reading: spin-up times out to FAULT, never feeds blind (" + n.out.status + ")");
        Sim j = new Sim();
        j.inTransfer = 1;
        for (int i = 0; i < 40; i++) j.step(in(true, false));
        Input x = in(false, true); x.jamFault = true;
        j.step(x);
        check(j.out.state == State.FAULT && j.out.feeder == 0 && j.out.transfer == 0, "Jam: fault stops ball movement");
        // Recovery timeout.
        Sim r = new Sim();
        r.inTransfer = 1;
        for (int i = 0; i < 40; i++) r.step(in(true, false));
        for (int i = 0; i < 300 && r.out.state != State.RECOVER_RPM; i++) r.step(in(false, true));
        for (int i = 0; i < 300; i++) { r.step(in(false, true)); r.rpm = 1500; }
        check(r.out.state == State.FAULT && r.out.status.contains("recover"), "Recovery timeout -> FAULT");
    }

    static void evidence() {
        // Phase 3 (R03): a steady, quantized reading AT the setpoint is normal, not "frozen". A reading stuck away
        // from the setpoint while the wheel is commanded is a frozen encoder and blocks the shot.
        Sim f = new Sim();
        f.inTransfer = 1;
        for (int i = 0; i < 40; i++) f.step(in(true, false));
        for (int i = 0; i < 40; i++) { f.rpm = 2000; f.step(in(false, false)); }   // encoder stuck on one value, off target
        for (int i = 0; i < 20; i++) { f.rpm = 2000; f.step(in(false, true)); }
        check(f.released == 0 && f.out.waitingFor.contains("frozen"), "Frozen encoder blocks the shot (" + f.out.waitingFor + ")");
        Sim q = new Sim();
        q.inTransfer = 1;
        for (int i = 0; i < 40; i++) q.step(in(true, false));
        for (int i = 0; i < 60; i++) { q.rpm = 3000; q.step(in(false, false)); }   // quantized steady reading at speed
        check(!q.out.status.contains("frozen"), "Steady quantized rpm at the setpoint is NOT flagged frozen");
        // Unexpected contact warning: rpm drops while waiting, not feeding.
        Sim u = new Sim();
        u.inTransfer = 1;
        for (int i = 0; i < 60; i++) u.step(in(true, false));
        u.rpm = 2500;
        u.step(in(false, false));
        check(u.out.status.contains("touching"), "Unexpected rpm drop before feeding is reported");
        ShotLog log = new ShotLog();
        ShotLog.Shot s = new ShotLog.Shot(); s.ball = "POLLEN"; s.rpmBefore = 3000; s.rpmMin = 2800; s.evidence = "ball left sensor, rpm dip 7%";
        log.add(s);
        log.outcome("made");
        String csv = log.toCsv();
        check(csv.startsWith("shot,") && csv.contains("made") && csv.split("\n").length == 2, "Shot log: CSV with outcome");
        check(csv.contains("6.7"), "Shot log: rpm drop percent");
    }

    static void helpers() {
        ServoSettleEstimate h = new ServoSettleEstimate(0.6, 0.05);
        h.command(0.3, 0);
        check(!h.ready(0.5) && h.ready(0.7), "Hood: first command waits a full move");
        h.command(0.5, 1.0);
        check(!h.ready(1.1) && h.ready(1.2), "Hood: 0.2 move waits 0.17 s");
        h.command(0.9, 2.0);
        h.command(0.5, 2.05);   // reversed halfway: never optimistic
        check(!h.ready(2.2), "Hood: a reversal keeps the longer wait");
    }
}
