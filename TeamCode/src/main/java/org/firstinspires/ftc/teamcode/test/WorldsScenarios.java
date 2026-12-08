package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.auto.FixedSpotShot;
import org.firstinspires.ftc.teamcode.match.MatchClock;
import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer.Architecture;
import org.firstinspires.ftc.teamcode.scoring.TipCounter;
import org.firstinspires.ftc.teamcode.setup.MechanismProfiles;
import org.firstinspires.ftc.teamcode.vision.hive.HiveState;

/** Worlds W01-W04: match clock, tip counter, fixed-spot preload gate, opt-in burst cadence. */
public final class WorldsScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    public static void main(String[] args) {
        clock();
        tipCounter();
        fixedSpot();
        burst();
        burstSetting();
        System.out.println("WORLDS CHECKS PASSED (" + passed + ")");
    }

    // ---------------------------------------------------------------- W01
    static void clock() {
        MatchClock c = new MatchClock(new MatchClock.Config());
        check(c.update(5) == null && Double.isNaN(c.remaining(5)), "no cue and no time before START");
        c.start(10);
        int endgame = 0, park = 0;
        for (double t = 10; t <= 131; t += 0.02) {
            MatchClock.Cue q = c.update(t);
            if (q == MatchClock.Cue.ENDGAME) { endgame++; check(Math.abs(c.remaining(t) - 60) < 0.05, "ENDGAME fires at 60 s left (" + c.remaining(t) + ")"); }
            if (q == MatchClock.Cue.PARK) { park++; check(Math.abs(c.remaining(t) - 15) < 0.05, "PARK fires at 15 s left (" + c.remaining(t) + ")"); }
        }
        check(endgame == 1 && park == 1, "each cue fires exactly once (" + endgame + ", " + park + ")");
        check(c.remaining(200) == 0, "remaining never goes below 0");
        check(c.describe(10 + 120 - 12).contains("GO PARK") && c.describe(10 + 30).startsWith("1:30 left"), "telemetry text: " + c.describe(40));
        MatchClock late = new MatchClock(new MatchClock.Config());
        late.start(0);
        check(late.update(110) == MatchClock.Cue.PARK && late.update(111) == null, "a long stall crossing both cues plays only the latest, then nothing");
        MatchClock off = new MatchClock(new MatchClock.Config());
        off.config().enabled = false;
        off.start(0);
        check(off.update(119) == null, "disabled clock never cues");
    }

    // ---------------------------------------------------------------- W02
    static void tipCounter() {
        TipCounter t = new TipCounter(new TipCounter.Config());
        t.reset("START");
        check(t.pollenToTip() == 8, "empty CELL: 8 POLLEN to tip");
        for (int i = 0; i < 7; i++) t.released(BallType.POLLEN);
        check(t.pollenToTip() == 1, "7 POLLEN: 1 more (7 does not tip)");
        TipCounter n = new TipCounter(new TipCounter.Config());
        for (int i = 0; i < 3; i++) n.released(BallType.NECTAR);
        check(n.pollenToTip() == 3, "3 NECTAR: 3 POLLEN more, as in the manual's starting CELL (" + n.pollenToTip() + ")");
        for (int i = 0; i < 3; i++) n.released(BallType.POLLEN);
        check(n.pollenToTip() == 0, "3 NECTAR + 3 POLLEN: tip expected");
        check(!n.hive(HiveState.FAR_UP, true), "first known state is not a tip");
        check(!n.hive(HiveState.AUDIENCE_UP, false), "a stale state is ignored");
        check(!n.hive(HiveState.TIPPING, true) && !n.hive(HiveState.UNKNOWN, true), "TIPPING / UNKNOWN never count");
        check(n.hive(HiveState.AUDIENCE_UP, true) && n.tipsSeen() == 1 && n.pollenToTip() == 8, "a fresh change of up CELL is a tip: counting restarts");
        check(!n.hive(HiveState.AUDIENCE_UP, true), "the same state again is not a tip");
        TipCounter u = new TipCounter(new TipCounter.Config());
        u.released(null);
        check(u.pollenToTip() == 7, "unknown ball type counts as the lighter POLLEN");
        check(u.describe().contains("partner") && u.describe().contains("misses"), "telemetry says what it cannot know");
    }

    // ---------------------------------------------------------------- W03
    static FixedSpotShot.Config fixedCfg() {
        FixedSpotShot.Config c = new FixedSpotShot.Config();
        c.enabled = true; c.measuredFor = FixedSpotShot.Cell.FAR;
        return c;
    }

    static FixedSpotShot.Input atSpot() {
        FixedSpotShot.Input in = new FixedSpotShot.Input();
        in.upInInit = FixedSpotShot.Cell.FAR; in.preloadStep = true; in.odometryUsable = true;
        in.alongIn = 24.5; in.rightIn = -0.5; in.spotAlongIn = 24; in.spotRightIn = 0; in.headingDeg = 0.8; in.turretDeg = 0.3;
        return in;
    }

    static void fixedSpot() {
        FixedSpotShot.Config off = new FixedSpotShot.Config();
        check(!FixedSpotShot.decide(off, atSpot()).useFixed, "OFF by default: the normal vision shot");
        FixedSpotShot.Config c = fixedCfg();
        FixedSpotShot.Verdict v = FixedSpotShot.decide(c, atSpot());
        check(v.useFixed && v.allowed, "armed, at the spot, turret centred, no camera: fires (" + v.why + ")");
        check(FixedSpotShot.armed(c, FixedSpotShot.Cell.FAR) && !FixedSpotShot.armed(c, FixedSpotShot.Cell.AUDIENCE) && !FixedSpotShot.armed(c, FixedSpotShot.Cell.NOT_SET),
                "armed only when the CELL said up in INIT is the one the spot was measured for");
        FixedSpotShot.Input in = atSpot(); in.upInInit = FixedSpotShot.Cell.NOT_SET;
        check(!FixedSpotShot.decide(c, in).useFixed, "up CELL not set in INIT: vision shot");
        in = atSpot(); in.upInInit = FixedSpotShot.Cell.AUDIENCE;
        check(!FixedSpotShot.decide(c, in).useFixed, "other CELL up: vision shot");
        FixedSpotShot.Config unmeasured = fixedCfg(); unmeasured.measuredFor = FixedSpotShot.Cell.NOT_SET;
        check(!FixedSpotShot.decide(unmeasured, atSpot()).useFixed, "spot never measured: vision shot");
        in = atSpot(); in.preloadStep = false;
        check(!FixedSpotShot.decide(c, in).useFixed, "only the preload shot uses the fixed spot");
        in = atSpot(); in.odometryUsable = false;
        v = FixedSpotShot.decide(c, in);
        check(v.useFixed && !v.allowed && v.why.contains("Pinpoint"), "timed legs: held (" + v.why + ")");
        in = atSpot(); in.alongIn = 27;
        check(!FixedSpotShot.decide(c, in).allowed, "3 in from the spot: held");
        in = atSpot(); in.headingDeg = 3;
        check(!FixedSpotShot.decide(c, in).allowed, "3 deg heading error: held");
        in = atSpot(); in.turretDeg = Double.NaN;
        check(!FixedSpotShot.decide(c, in).allowed, "turret angle unknown: held");
        in.turretHeldStraight = true;
        check(FixedSpotShot.decide(c, in).allowed, "servo turret held straight (no feedback): fires");
        in = atSpot(); in.turretDeg = 4;
        check(!FixedSpotShot.decide(c, in).allowed, "turret not on centre: held");
        in = atSpot(); in.cameraFresh = true; in.cameraState = HiveState.AUDIENCE_UP;
        v = FixedSpotShot.decide(c, in);
        check(!v.allowed && v.why.contains("other CELL"), "camera veto: it sees the other CELL up (" + v.why + ")");
        in = atSpot(); in.cameraFresh = true; in.cameraState = HiveState.FAR_UP; in.cameraErrorDeg = 5; in.cameraToleranceDeg = 2;
        check(!FixedSpotShot.decide(c, in).allowed, "camera veto: fixed aim 5 deg off the CELL");
        in.cameraErrorDeg = 1;
        check(FixedSpotShot.decide(c, in).allowed, "camera agrees: fires");
        in = atSpot(); in.cameraFresh = false; in.cameraState = HiveState.AUDIENCE_UP;
        check(FixedSpotShot.decide(c, in).allowed, "a stale camera state does not veto");
        check(FixedSpotShot.Cell.fromNumber(1) == FixedSpotShot.Cell.FAR && FixedSpotShot.Cell.fromNumber(2) == FixedSpotShot.Cell.AUDIENCE
                && FixedSpotShot.Cell.fromNumber(7) == FixedSpotShot.Cell.NOT_SET && FixedSpotShot.Cell.AUDIENCE.next() == FixedSpotShot.Cell.NOT_SET, "cell numbers");
    }

    // ---------------------------------------------------------------- W04
    /** Integrated transfer, stage sensor, a flywheel that loses 10 % per ball and recovers with a 0.35 s time constant. */
    static final class Sim {
        final ScoringSequencer seq;
        double t, rpm = 3000, target = 3000, feedProgress, behindProgress, firstRelease = Double.NaN, lastRelease = Double.NaN;
        boolean staged = true, autoShoot = true, manual, aimOk = true, wheelBall;
        int behind = 2, released, bursts;
        BallType[] types = {BallType.POLLEN, BallType.POLLEN, BallType.POLLEN};
        int index;

        Sim(double burstTol) { this(burstTol, 1.0); }

        Sim(double burstTol, double windowSec) {
            ScoringSequencer.Config c = new ScoringSequencer.Config();
            c.burstRpmTolerance = burstTol; c.burstWindowSec = windowSec;
            seq = new ScoringSequencer(c);
        }

        void step() {
            t += 0.02;
            ScoringSequencer.Input in = new ScoringSequencer.Input();
            in.nowSec = t; in.flywheelEnabled = true; in.autoShoot = autoShoot; in.manualShoot = manual;
            in.rpm = rpm; in.targetRpm = target; in.batteryVolts = 12.5;
            BallType type = types[Math.min(index, types.length - 1)];
            in.stageSensor = true; in.ballAtStage = staged; in.sensedType = staged ? type : null;
            in.compCalibrated = true; in.compReady = true; in.compSetFor = type; in.hoodCalibrated = true; in.hoodReady = true;
            in.aimOk = aimOk; in.aimWhy = aimOk ? "" : "aiming";
            in.architecture = Architecture.INTEGRATED_TRANSFER;
            ScoringSequencer.Output o = seq.update(in);
            if (o.status.contains("BURST")) bursts++;
            if (o.shotReleased) { released++; if (Double.isNaN(firstRelease)) firstRelease = t; lastRelease = t; }
            if (staged && o.transfer > 0 && (o.state == ScoringSequencer.State.FEED_ONE_BALL || o.state == ScoringSequencer.State.CONFIRM_EXIT)) {
                feedProgress += 0.02;
                if (feedProgress >= 0.1) { staged = false; feedProgress = 0; wheelBall = true; index++; }
            }
            if (!staged && behind > 0 && o.transfer > 0 && o.state != ScoringSequencer.State.FEED_ONE_BALL && o.state != ScoringSequencer.State.CONFIRM_EXIT) {
                behindProgress += 0.02;
                if (behindProgress >= 0.08) { behind--; staged = true; behindProgress = 0; }
            }
            double want = o.flywheelOn ? target : 0;
            rpm += (want - rpm) * 0.02 / 0.35;
            if (wheelBall) { rpm *= 0.9; wheelBall = false; }
        }

        void run(double sec) { for (double e = 0; e < sec; e += 0.02) step(); }
    }

    static void burst() {
        Sim normal = new Sim(Double.NaN);
        normal.run(8);
        Sim fast = new Sim(0.08);
        fast.run(8);
        check(normal.released == 3 && fast.released == 3, "both release all 3 balls (" + normal.released + ", " + fast.released + ")");
        double slow = normal.lastRelease - normal.firstRelease, quick = fast.lastRelease - fast.firstRelease;
        check(normal.bursts == 0, "burst OFF (default): never bursts");
        check(fast.bursts > 0 && quick < slow - 0.15, String.format("burst ON: 3 balls faster (%.2f s vs %.2f s)", quick, slow));
        Sim mixed = new Sim(0.08);
        mixed.types = new BallType[]{BallType.POLLEN, BallType.NECTAR, BallType.POLLEN};
        mixed.run(8);
        check(mixed.released == 3 && mixed.bursts == 0, "mixed types never burst (compression/hood must re-settle)");
        Sim aim = new Sim(0.08);
        aim.run(1.0);
        int before = aim.released;
        aim.aimOk = false;
        aim.run(2);
        check(aim.released == before, "burst never skips the aim check");
        Sim man = new Sim(0.08);
        man.autoShoot = false; man.manual = true;
        man.run(8);
        check(man.bursts == 0, "manual shots never burst");
        Sim late = new Sim(0.08, 0.05);
        late.run(8);
        check(late.released == 3 && late.bursts == 0, "outside the burst window the next ball waits for full speed");
    }

    static void burstSetting() {
        MechanismProfiles m = new MechanismProfiles();
        ScoringSequencer.Config c = new ScoringSequencer.Config();
        m.applyTo(c);
        check(Double.isNaN(c.burstRpmTolerance), "Setup 7 default: burst OFF");
        m.cycleBurst();
        check(Math.abs(m.burstRpmTolerance - 0.06) < 1e-9, "Create+L1: 6 %");
        m.cycleBurst(); m.cycleBurst();
        check(Math.abs(m.burstRpmTolerance - 0.10) < 1e-9, "then 8 %, 10 %");
        MechanismProfiles back = MechanismProfiles.fromText(m.toText());
        check(Math.abs(back.burstRpmTolerance - 0.10) < 1e-9, "saved and read back");
        back.applyTo(c);
        check(Math.abs(c.burstRpmTolerance - 0.10) < 1e-9, "applied to the sequencer");
        m.cycleBurst();
        check(Double.isNaN(m.burstRpmTolerance) && Double.isNaN(MechanismProfiles.fromText(m.toText()).burstRpmTolerance), "and back to OFF");
        MechanismProfiles bad = MechanismProfiles.fromText("revision=1\nburstRpmTolerance=0.5\n");
        check(Double.isNaN(bad.burstRpmTolerance), "an out-of-range band (50 %) is OFF");
        check(Double.isNaN(MechanismProfiles.fromText("revision=1\n").burstRpmTolerance), "old Setup 7 files (no key) stay OFF");
    }
}
