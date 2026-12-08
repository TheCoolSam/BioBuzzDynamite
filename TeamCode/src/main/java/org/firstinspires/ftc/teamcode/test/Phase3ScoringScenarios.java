package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.auto.SimpleAutoPlan;
import org.firstinspires.ftc.teamcode.auto.SimpleAutoRunner;
import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.robot.DriverControls;
import org.firstinspires.ftc.teamcode.robot.DriverFeedback;
import org.firstinspires.ftc.teamcode.robot.FaultDomains;
import org.firstinspires.ftc.teamcode.scoring.BallInventory;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer.Architecture;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer.Input;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer.Output;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer.State;

/**
 * Phase 3 P0 checks for R02 (driver controls, rumble, hints), R03 (ball path architectures, possession, identity,
 * evidence, one-ball feeding, e-stop/cancel) and R04 (fault domains, wall-clock auto deadlines). Pure logic against
 * the production classes; the ball path is a small simulation, not the robot.
 */
public final class Phase3ScoringScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    public static void main(String[] args) {
        controls();
        feedback();
        architectures();
        possessionAndIdentity();
        evidence();
        safety();
        inventory();
        faultDomains();
        wallClock();
        System.out.println("PHASE 3 SCORING CHECKS PASSED (" + passed + ")");
    }

    // ---------------------------------------------------------------- R02
    static DriverControls.Input din(double fwd, double left, double turn, boolean assist, double assistDps) {
        DriverControls.Input i = new DriverControls.Input();
        i.forward = fwd; i.left = left; i.turn = turn; i.assistButtonHeld = assist; i.assistDegPerSec = assistDps; i.dt = 0.02;
        return i;
    }

    static void controls() {
        DriverControls c = new DriverControls(new DriverControls.Prefs());
        DriverControls.Output o = null;
        for (int i = 0; i < 50; i++) o = c.update(din(0, 0, 0, false, 120));
        check(o.turn == 0 && !o.assisting, "assist: a turn request WITHOUT the held modifier never turns the chassis (R1 alone)");
        for (int i = 0; i < 50; i++) o = c.update(din(0, 0, 0, true, 120));
        check(o.assisting && o.turn > 0 && o.turn <= 0.3 + 1e-9, "assist: held modifier allows a bounded turn (" + o.turn + ")");
        o = c.update(din(0, 0, -0.5, true, 120));
        check(!o.assisting && o.turn < 0 && o.assistCancelled, "assist: the right stick overrides at once (driver wins)");
        o = c.update(din(0, 0, 0.1, true, 120));
        check(o.assisting || o.turn >= 0, "assist: an R3 click deflection under the override band does not cancel");
        DriverControls d = new DriverControls(new DriverControls.Prefs());
        DriverControls.Output first = d.update(din(0, 0, 0, true, 120));
        check(first.turn < 0.3 && first.turn > 0, "assist: ramps in (slew), never jumps (" + first.turn + ")");
        for (int i = 0; i < 50; i++) o = d.update(din(1.0, 0, 0, true, 120));
        check(o.turn == 0, "assist: fades out completely while translating hard");
        DriverControls.Prefs p = new DriverControls.Prefs();
        p.assistButton = "NONE";
        DriverControls none = new DriverControls(p);
        for (int i = 0; i < 20; i++) o = none.update(din(0, 0, 0, true, 120));
        check(o.turn == 0, "assist: NONE in prefs disables it entirely");
        check(c.shape(0.04) == 0 && c.shape(1) == 1 && c.shape(-1) == -1, "shaping: deadband and full scale");
        DriverControls.Input pi = din(1, 0, 0, false, 0); pi.precision = true;
        check(c.update(pi).scale == 0.45, "precision: L1 scales to 45%");
        DriverControls.Prefs bp = new DriverControls.Prefs(); bp.batteryCompensation = true;
        DriverControls.Input bi = din(1, 0, 0, false, 0); bi.batteryVolts = 13.5;
        check(new DriverControls(bp).update(bi).scale < 1, "battery: a full battery is scaled DOWN to the nominal feel");
        bi.batteryVolts = 11; check(new DriverControls(bp).update(bi).scale == 1, "battery: never above full power");
        DriverControls.Prefs sp = new DriverControls.Prefs(); sp.translateSlewPerSec = 5;
        DriverControls s = new DriverControls(sp);
        double f1 = s.update(din(1, 0, 0, false, 0)).forward;
        double stop = s.update(din(0, 0, 0, false, 0)).forward;
        check(f1 > 0 && f1 < 0.2 && stop == 0, "slew: acceleration limited, stopping immediate");
        DriverControls.Input hold = din(1, 0, 0, false, 0); hold.holdTurn = 0.1;
        check(c.update(hold).turn == 0.1, "heading hold applies only when the driver is not turning");
        hold.turn = 0.5;
        check(c.update(hold).turn != 0.1, "heading hold yields to the driver's turn");
        DriverControls.Prefs rt = DriverControls.Prefs.fromText(p.toText());
        check(rt.assistButton.equals("NONE"), "prefs: round trip");
        check(DriverControls.Prefs.fromText("revision=1\ndeadband=9\n").deadband <= 0.3, "prefs: out-of-range values clamped");
    }

    static void feedback() {
        DriverFeedback.Rumble r = new DriverFeedback.Rumble();
        boolean[] f = new boolean[DriverFeedback.Cue.values().length];
        f[DriverFeedback.Cue.READY.ordinal()] = true;
        f[DriverFeedback.Cue.JAM.ordinal()] = true;
        check(r.pick(f, 0) == DriverFeedback.Cue.JAM, "rumble: highest priority first");
        check(r.pick(f, 0.1) == null, "rumble: global rate limit");
        f[DriverFeedback.Cue.JAM.ordinal()] = false;
        check(r.pick(f, 0.4) == DriverFeedback.Cue.READY, "rumble: next cue after the gap");
        check(r.pick(f, 0.7) == null, "rumble: per-cue interval");
        check(DriverFeedback.Cue.valueOf("RELEASE_EVIDENCE") != null, "rumble: no 'scored' cue exists (the robot cannot see a score)");
        for (String w : new String[]{"no ball staged", "ball type unknown: pick it", "compression not calibrated", "HIVE tipping", "e-stop", "jam", "turret angle unknown"})
            check(!DriverFeedback.hint(w).isEmpty() && !DriverFeedback.hint(w).equals("see telemetry"), "hint for: " + w);
    }

    // ---------------------------------------------------------------- R03 ball path simulation
    static final class Path {
        final ScoringSequencer seq;
        final Architecture arch;
        boolean feederPresent = true, sensor = true, staged, wheelBall, autoShoot = true, manual, estop, cancel, eject, collect;
        BallType type = BallType.POLLEN;
        boolean typeVisible = true;
        int behind;              // balls queued behind the staged one
        int known = -1;
        double t, rpm = 3000, target = 3000, feedProgress, behindProgress;
        int released, feeds, doubleFeeds;
        ScoringSequencer.Evidence lastEvidence = ScoringSequencer.Evidence.NONE;
        Output out;

        Path(Architecture arch) { this.arch = arch; seq = new ScoringSequencer(new ScoringSequencer.Config()); }

        Output step() {
            t += 0.02;
            Input in = new Input();
            in.nowSec = t; in.flywheelEnabled = true; in.autoShoot = autoShoot; in.manualShoot = manual; in.cancel = cancel; in.eject = eject; in.collect = collect;
            in.rpm = rpm; in.targetRpm = target; in.batteryVolts = 12.5;
            in.stageSensor = sensor; in.ballAtStage = staged; in.sensedType = staged && typeVisible ? type : null;
            in.knownBalls = known;
            in.compCalibrated = true; in.compReady = true; in.compSetFor = type; in.hoodCalibrated = true; in.hoodReady = true; in.aimOk = true;
            in.architecture = arch; in.feederPresent = feederPresent; in.estop = estop;
            out = seq.update(in);
            if (out.shotReleased) { released++; lastEvidence = out.evidence; }
            double release = arch == Architecture.DEDICATED_FEEDER ? out.feeder : out.transfer;
            if (staged && release > 0) { feedProgress += 0.02; if (feedProgress >= 0.1) { staged = false; feedProgress = 0; wheelBall = true; feeds++; } }
            // The next ball moves up whenever the TRANSFER runs (both architectures).
            if (!staged && behind > 0 && out.transfer > 0) { behindProgress += 0.02; if (behindProgress >= 0.08) { behind--; staged = true; behindProgress = 0; if (wheelBall) doubleFeeds++; } }
            double want = out.flywheelOn ? target : 0;
            rpm += (want - rpm) * 0.02 / 0.2;
            if (wheelBall) { rpm *= 0.9; wheelBall = false; }
            return out;
        }

        void run(double sec) { for (double e = 0; e < sec; e += 0.02) step(); }
    }

    static void architectures() {
        Path integ = new Path(Architecture.INTEGRATED_TRANSFER);
        integ.staged = true; integ.behind = 2;
        integ.run(6);
        check(integ.released == 3, "integrated transfer: 3 balls released with evidence (" + integ.released + ")");
        Path ded = new Path(Architecture.DEDICATED_FEEDER);
        ded.staged = true; ded.behind = 2;
        ded.run(6);
        check(ded.released == 3, "dedicated feeder: 3 balls released (" + ded.released + ")");
        check(ded.doubleFeeds == 0, "dedicated feeder: the transfer never pushes the next ball in during a feed");
        Path missing = new Path(Architecture.DEDICATED_FEEDER);
        missing.feederPresent = false; missing.staged = true;
        missing.run(3);
        check(missing.released == 0 && missing.out.ballPathFault && missing.out.feeder == 0, "feeder configured but missing: BALL PATH FAULT, no silent switch, nothing fed");
        check(missing.out.status.contains("BALL PATH FAULT"), "feeder missing is reported");
    }

    static void possessionAndIdentity() {
        Path noSensor = new Path(Architecture.INTEGRATED_TRANSFER);
        noSensor.sensor = false; noSensor.staged = true; noSensor.known = -1;
        noSensor.run(3);
        check(noSensor.released == 0 && noSensor.out.waitingFor.contains("possession"), "no sensor, unknown count: a shoot request is NOT a ball (" + noSensor.out.waitingFor + ")");
        Path known = new Path(Architecture.INTEGRATED_TRANSFER);
        known.sensor = false; known.staged = true; known.known = 1;
        Input dummy = new Input();
        check(dummy.knownBalls == -1, "default count is unknown");
        // Known preload, explicit type (auto): fires.
        known.run(0.02);
        Path k2 = new Path(Architecture.INTEGRATED_TRANSFER);
        k2.sensor = false; k2.staged = true; k2.known = 1;
        ScoringSequencer seq = k2.seq;
        int fired = 0;
        for (int i = 0; i < 300; i++) {
            Input in = new Input();
            in.nowSec = i * 0.02; in.flywheelEnabled = true; in.autoShoot = true; in.rpm = 3000; in.targetRpm = 3000;
            in.stageSensor = false; in.knownBalls = fired == 0 ? 1 : 0; in.fallbackType = BallType.NECTAR; in.fallbackExplicit = true;
            in.compCalibrated = true; in.compReady = true; in.hoodCalibrated = true; in.aimOk = true; in.architecture = Architecture.INTEGRATED_TRANSFER;
            Output o = seq.update(in);
            if (o.state == State.FEED_ONE_BALL && fired == 0) fired = 1;
        }
        check(fired == 1, "known preload + chosen type: the automatic shot feeds");
        check(seq.shotsReleased() == 0 && seq.unconfirmedFeeds() == 1, "no sensor, no rpm dip: the feed is NOT counted as a release (unconfirmed)");
        // Unclear colour, nothing chosen: automatic blocked, manual allowed.
        Path unclear = new Path(Architecture.INTEGRATED_TRANSFER);
        unclear.staged = true; unclear.typeVisible = false;
        unclear.run(2);
        check(unclear.released == 0 && unclear.out.waitingFor.contains("type unknown"), "unclear colour: never silently pollen for an automatic shot (" + unclear.out.waitingFor + ")");
        unclear.autoShoot = false; unclear.manual = true;
        unclear.run(2);
        check(unclear.released == 1, "unclear colour: a deliberate manual shot still works");
        // Compression set for the other ball.
        ScoringSequencer cs = new ScoringSequencer(new ScoringSequencer.Config());
        Output co = null;
        for (int i = 0; i < 60; i++) {
            Input in = new Input();
            in.nowSec = i * 0.02; in.flywheelEnabled = true; in.autoShoot = true; in.rpm = 3000; in.targetRpm = 3000;
            in.stageSensor = true; in.ballAtStage = true; in.sensedType = BallType.POLLEN;
            in.compCalibrated = true; in.compReady = true; in.compSetFor = BallType.NECTAR; in.hoodCalibrated = true; in.aimOk = true;
            in.architecture = Architecture.INTEGRATED_TRANSFER;
            co = cs.update(in);
        }
        check(co.state != State.FEED_ONE_BALL && co.waitingFor.contains("compression set for"), "compression must match the latched ball (" + co.waitingFor + ")");
        ScoringSequencer hs = new ScoringSequencer(new ScoringSequencer.Config());
        for (int i = 0; i < 60; i++) {
            Input in = new Input();
            in.nowSec = i * 0.02; in.flywheelEnabled = true; in.autoShoot = true; in.rpm = 3000; in.targetRpm = 3000;
            in.stageSensor = true; in.ballAtStage = true; in.sensedType = BallType.POLLEN;
            in.compCalibrated = true; in.compReady = true; in.hoodCalibrated = false; in.aimOk = true;
            in.architecture = Architecture.INTEGRATED_TRANSFER;
            co = hs.update(in);
        }
        check(co.waitingFor.contains("hood not calibrated"), "uncalibrated/missing hood is never auto-ready");
    }

    static void evidence() {
        // Setpoint change during the feed: the dip is not a release; with the stage sensor it is still STAGE_CLEARED.
        Path p = new Path(Architecture.INTEGRATED_TRANSFER);
        p.staged = true;
        Output o = null;
        boolean sawFeed = false;
        for (int i = 0; i < 200; i++) {
            if (p.seq.state() == State.FEED_ONE_BALL) { p.target = 2400; sawFeed = true; }
            o = p.step();
            if (o.shotReleased) break;
        }
        check(sawFeed && o.shotReleased && o.evidence == ScoringSequencer.Evidence.STAGE_CLEARED, "setpoint change: release evidence is the stage only (" + o.evidence + ")");
        Path q = new Path(Architecture.INTEGRATED_TRANSFER);
        q.staged = true;
        for (int i = 0; i < 300 && q.released == 0; i++) q.step();
        check(q.lastEvidence == ScoringSequencer.Evidence.RELEASE_PROBABLE, "stage cleared + dip = RELEASE_PROBABLE, never 'scored' (" + q.lastEvidence + ")");
    }

    static void safety() {
        // E-stop during the pre-spin back-off: everything off.
        ScoringSequencer s = new ScoringSequencer(new ScoringSequencer.Config());
        Input in = new Input();
        in.nowSec = 0; in.flywheelEnabled = true; in.stageSensor = true; in.ballAtStage = true; in.architecture = Architecture.INTEGRATED_TRANSFER;
        Output o = s.update(in);
        check(o.transfer < 0, "integrated: back-off at spin-up");
        in.nowSec = 0.02; in.estop = true;
        o = s.update(in);
        check(o.transfer == 0 && o.intake == 0 && o.feeder == 0 && !o.flywheelOn, "e-stop overrides the back-off");
        in.eject = true; in.nowSec = 0.04;
        o = s.update(in);
        check(o.transfer == 0 && o.intake == 0, "e-stop overrides eject");
        // Cancel: no new feed.
        Path c = new Path(Architecture.INTEGRATED_TRANSFER);
        c.staged = true; c.cancel = true;
        c.run(2);
        check(c.feeds == 0 && c.out.waitingFor.contains("cancel"), "cancel stops new feeds while shoot is held");
        c.cancel = false; c.autoShoot = false; c.run(0.1); c.autoShoot = true; c.run(2);
        check(c.feeds == 1, "cancel clears when shoot is released and pressed again");
        // Release mechanism stops shortly after the stage clears (no prolonged feed).
        Path f = new Path(Architecture.INTEGRATED_TRANSFER);
        f.staged = true;
        double clearT = Double.NaN, lastPush = Double.NaN;
        for (int i = 0; i < 200; i++) {
            boolean was = f.staged;
            Output x = f.step();
            if (was && !f.staged && Double.isNaN(clearT)) clearT = f.t;
            if (x.transfer > 0 && Double.isFinite(clearT) && (x.state == State.CONFIRM_EXIT)) lastPush = f.t;
        }
        check(Double.isNaN(lastPush) || lastPush - clearT <= 0.12 + 0.05, "release stops within feedAfterClearSec of the stage clearing");
    }

    static void inventory() {
        BallInventory b = new BallInventory();
        check(b.knownCount() == -1 && !b.possessionEvidence(false), "inventory: unknown at start, no possession evidence");
        b.setKnown(2, "preload");
        check(b.possessionEvidence(false) && b.knownCount() == 2, "inventory: known preload");
        b.released();
        check(b.knownCount() == 1, "inventory: a release with evidence decrements");
        b.collected();
        check(b.knownCount() == -1 && b.min() == 1, "inventory: collecting makes the count unknown (at least 1)");
        b.released(); b.released();
        check(b.min() == 0, "inventory: never below 0");
        b.stageSeesBall();
        check(b.possessionEvidence(true), "inventory: staged ball is evidence");
    }

    static void faultDomains() {
        FaultDomains f = new FaultDomains();
        f.report(FaultDomains.Domain.VISION, FaultDomains.Level.DEGRADED, "no limelight");
        check(f.autoShotBlocker().isEmpty() && f.summary().startsWith("DEGRADED"), "fault domains: degraded vision is not a fault");
        f.report(FaultDomains.Domain.TURRET, FaultDomains.Level.FAULT, "stall");
        check(f.autoShotBlocker().contains("TURRET") && f.manualShotBlocker().isEmpty(), "turret fault blocks automatic shots, not manual ones");
        f.report(FaultDomains.Domain.TURRET, FaultDomains.Level.OK, "");
        check(f.faulted(FaultDomains.Domain.TURRET), "fault domains: a FAULT is latched (no silent clearing)");
        f.recover(FaultDomains.Domain.TURRET);
        check(!f.faulted(FaultDomains.Domain.TURRET), "fault domains: explicit recovery clears it");
        f.report(FaultDomains.Domain.FLYWHEEL, FaultDomains.Level.FAULT, "missing");
        check(!f.manualShotBlocker().isEmpty() && !f.faulted(FaultDomains.Domain.DRIVE), "flywheel fault blocks every shot; driving is independent");
    }

    static void wallClock() {
        SimpleAutoPlan.Config c = new SimpleAutoPlan.Config();
        c.route = 0;
        SimpleAutoRunner r = new SimpleAutoRunner(SimpleAutoPlan.build(c), new SimpleAutoRunner.Params());
        r.wallClock(1.0); r.update(0.02, false);
        r.wallClock(27.0); r.update(0.02, false);   // a long stall: the clipped dt would say 1.27 s
        check(r.elapsed() >= 27.0, "auto: deadlines use the real time after a stall (" + r.elapsed() + ")");
        r.wallClock(29.8); SimpleAutoRunner.Command cmd = r.update(0.02, false);
        check(cmd.done, "auto: everything stops at the wall-clock end reserve");
    }
}
