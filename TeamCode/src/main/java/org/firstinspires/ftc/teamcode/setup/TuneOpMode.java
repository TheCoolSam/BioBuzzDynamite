package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.BioBuzzMatchTeleOp;
import org.firstinspires.ftc.teamcode.match.AllianceColor;
import org.firstinspires.ftc.teamcode.match.MatchSetup;
import org.firstinspires.ftc.teamcode.match.TuneSession;
import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.scoring.FlightPhysics;
import org.firstinspires.ftc.teamcode.scoring.FlightTimeTable;
import org.firstinspires.ftc.teamcode.scoring.IntakeDipCounter;
import org.firstinspires.ftc.teamcode.scoring.LauncherSetup;
import org.firstinspires.ftc.teamcode.scoring.LeadLearner;
import org.firstinspires.ftc.teamcode.scoring.ShooterCalibrationStorage;
import org.firstinspires.ftc.teamcode.scoring.ShotTable;
import org.firstinspires.ftc.teamcode.scoring.TouchpadCall;
import org.firstinspires.ftc.teamcode.turret.TurretSetup;
import org.firstinspires.ftc.teamcode.vision.hive.HiveCalibration;

import java.util.List;
import java.util.Locale;

/**
 * Tune: Everything. One OpMode that walks through every tuning step in order, skips what is already saved and OK,
 * remembers what is done across restarts (biobuzz_tune_progress.txt) and moves on by itself when a step saves.
 *
 * <p>Each step is the same setup OpMode as on its own (same buttons, same screen), plus:
 * <ul>
 *   <li><b>Click the touchpad</b> to START a step (its own INIT screen shows first).</li>
 *   <li><b>Two fingers on the touchpad for 1 s</b> = finish this step now (done if it saved, otherwise skipped).</li>
 *   <li>When a step saves, the next one starts after 5 s; click the touchpad to stay.</li>
 *   <li>The Driver Station STOP stops everything, always.</li>
 * </ul>
 * INIT: D-pad up/down picks a step, Cross = redo it even if done, Square = forget it. Create+Square / Create+Circle
 * = alliance BLUE / RED (for the moving-shot step).
 */
@TeleOp(name = "Tune: Everything (2 h)", group = "Setup")
public final class TuneOpMode extends LinearOpMode implements HostedOpMode.Host {
    static final String[] IDS = {"pad", "pidf", "limits", "sysid", "feed", "counter", "camera", "shots", "flight", "moving"};
    static final String[] TITLES = {
            "Touchpad check", "Flywheel PIDF (self-tune)", "Turret limits (finds them itself)", "Turret AutoTune (4c)",
            "Intake + transfer + feeder (7)", "Ball counter (7b, optional)", "Camera + HIVE (6)", "Stationary shots (8)",
            "Flight times (physics)", "Moving shots (learn the lead)"};
    static final int[] MINUTES = {1, 5, 10, 10, 10, 8, 15, 35, 1, 25};
    static final String[] HOW = {
            "Swipe UP once, then RIGHT once, then click.",
            "Robot still, flywheel clear. Cross starts the self-tune (about a minute). It saves itself.",
            "Robot ON BLOCKS. L1/R1 to step 5 ZERO (turret on the mark, Triangle), R1 to 7 LIMITS, HOLD R2 then L2, Options saves.",
            "Robot on blocks. Hold Cross to measure, then hold Square to compare, Options saves if better.",
            "Follow the screen; Options saves when all three are tuned.",
            "Needs the counted motor's encoder cable. Pick the motor, empty run (Square), ball run (Cross), Triangle, Options saves.",
            "Follow the screen; Options saves.",
            "Drive to 3-5 distances. LB load, RT fire, then click = made or swipe the miss. Options twice proposes the table.",
            "Nothing moves: works the flight times out from the tuned shots.",
            "Match controls. Drive slowly past the HIVE and shoot ONE ball at a time; click/swipe each. Speeds: 6, 10, 14, 20 in/s."};

    private final TuneProgress progress = TuneProgress.fromText(BringUpStorage.read(TuneProgress.FILE));
    private final TouchpadCall calls = new TouchpadCall(PadSignals.savedConfig());
    private final PadSignals signals = new PadSignals();
    private final boolean[] was = new boolean[16];
    private boolean finishNow, clickedToStart;
    private double twoFingerSince = Double.NaN, doneAt = Double.NaN, lastCheck;
    private boolean doneSeen;
    private int current = -1;
    private String startFile = "", note = "";
    private double[] startPidf;

    @Override public void runOpMode() throws InterruptedException {
        org.firstinspires.ftc.teamcode.robot.BulkReads.auto(hardwareMap);   // one bulk read per hub, refreshed automatically
        boolean[] redo = new boolean[IDS.length];
        int cursor = 0;
        while (!isStarted() && !isStopRequested()) {
            boolean[] ok = savedOk();
            if (press(0, gamepad1.dpad_down)) cursor = (cursor + 1) % IDS.length;
            if (press(1, gamepad1.dpad_up)) cursor = (cursor + IDS.length - 1) % IDS.length;
            if (press(2, gamepad1.a)) redo[cursor] = !redo[cursor];
            if (press(3, gamepad1.x && !gamepad1.back)) { progress.forget(IDS[cursor]); save(); }
            if (gamepad1.back && gamepad1.x) MatchSetup.setAlliance(AllianceColor.BLUE);
            if (gamepad1.back && gamepad1.b) MatchSetup.setAlliance(AllianceColor.RED);
            int first = TuneProgress.next(0, IDS, ok, redo, progress);
            telemetry.addLine("TUNE: EVERYTHING. START, then click the touchpad to begin each step.");
            telemetry.addLine("Two fingers on the touchpad 1 s = finish/skip a step. D-pad: pick, Cross: redo, Square: forget.");
            telemetry.addData("Alliance (Create+Square/Circle)", MatchSetup.alliance());
            int left = 0;
            for (int i = 0; i < IDS.length; i++) {
                boolean todo = redo[i] || !(progress.done(IDS[i]) || ok[i]);
                if (todo) left += MINUTES[i];
                telemetry.addLine(String.format(Locale.US, "%s%d %s: %s%s", i == cursor ? "> " : "  ", i + 1, TITLES[i],
                        redo[i] ? "REDO" : progress.done(IDS[i]) ? progress.describe(IDS[i]) : optionalSkip(i) ? "optional, skipped (needs the intake encoder): Cross to do it"
                                : ok[i] ? "already saved, skipped" : progress.describe(IDS[i]),
                        i == first ? "  <- starts here" : ""));
            }
            telemetry.addData("Time left (estimate)", "%d min", left);
            telemetry.update();
        }
        int from = 0;
        try {
            while (opModeIsActive()) {
                int i = TuneProgress.next(from, IDS, savedOk(), redo, progress);
                if (i < 0) { allDone(); return; }
                redo[i] = false;
                runStep(i);
                from = i + 1;
            }
        } finally {
            TuneSession.clear();
            try { telemetry.log().clear(); } catch (RuntimeException ignored) { }
        }
    }

    // ---------------------------------------------------------------- steps

    private void runStep(int i) throws InterruptedException {
        current = i;
        finishNow = false; clickedToStart = false; doneSeen = false; doneAt = Double.NaN; twoFingerSince = Double.NaN; note = "";
        startFile = fileText(i);
        startPidf = pidf();
        header(i, "click the touchpad to START");
        switch (IDS[i]) {
            case "pad": padStep(); break;
            case "flight": flightStep(); break;
            case "moving": movingStep(); break;
            default: hostStep(i);
        }
        if (!opModeIsActive()) return;
        if (IDS[i].equals("shots") && !fileText(i).equals(startFile)) { doneSeen = true; note = "new shots saved"; }
        if (doneSeen) progress.markDone(IDS[i], note.isEmpty() ? null : note);
        else progress.markSkipped(IDS[i]);
        save();
        if (doneSeen) signals.show(gamepad1, PadSignals.State.DONE, getRuntime());
    }

    private void hostStep(int i) throws InterruptedException {
        HostedOpMode step;
        switch (IDS[i]) {
            case "pidf": { MatchTuningOpMode m = new MatchTuningOpMode(); m.startPage = 3; step = m; break; }
            case "limits": { CrTurretSetupOpMode c = new CrTurretSetupOpMode(); TurretSetup s = MatchSettings.turretSetup(); c.startStep = s.directionVerified && s.ratioVerified ? 4 : 0; step = c; break; }
            case "sysid": step = new TurretSystemIdOpMode(); break;
            case "feed": step = new MechanismTestOpMode(); break;
            case "counter": step = new BallCounterSetupOpMode(); break;
            case "camera": step = new VisionCalibrationOpMode(); break;
            default: step = new ShooterAutoTuneOpMode();
        }
        try { step.runHosted(this, hardwareMap, telemetry); }
        catch (RuntimeException e) { note = "stopped with an error: " + e.getMessage(); doneSeen = false; }
    }

    /** Touchpad direction check: swipe up, swipe right, click. */
    private void padStep() {
        TouchpadCall.Config c = calls.config();
        int stage = 0;
        String msg = "Swipe UP once (one finger, quick, lift it).";
        while (opModeIsActive() && !finishNow) {
            double now = getRuntime();
            boolean wasDown = calls.fingerDown();
            TouchpadCall.Call call = PadSignals.read(calls, gamepad1, now);
            twoFingers(now);
            if (wasDown && !calls.fingerDown() && stage < 2) {
                double[] m = calls.lastRawMove();
                if (TouchpadCall.learnSigns(c, stage == 0, m[0], m[1])) { stage++; msg = stage == 1 ? "Now swipe RIGHT once." : "Now CLICK the touchpad (press it down)."; }
                else msg = "Did not see a clear swipe " + (stage == 0 ? "UP" : "RIGHT") + ": try again.";
            } else if (stage == 2 && call != null && call.made()) {
                progress.padXSign = c.xSign; progress.padYSign = c.ySign; progress.padChecked = true;
                note = "touchpad ok";
                doneSeen = true;
                break;
            } else if (stage == 2 && call != null) msg = "Read as " + call + ". Now CLICK (press the pad down).";
            telemetry.addLine("TOUCHPAD CHECK");
            telemetry.addLine(msg);
            telemetry.addData("Finger", "%s  x %.2f  y %.2f  click %s", gamepad1.touchpad_finger_1 ? "down" : "up", gamepad1.touchpad_finger_1_x, gamepad1.touchpad_finger_1_y, gamepad1.touchpad);
            telemetry.update();
        }
    }

    /** Flight times from the tuned shots. Writes rows only where none exist (Square replaces all). */
    private void flightStep() {
        ShotTable shots = MatchSettings.shots();
        LauncherSetup launcher = BringUpStorage.launcher();
        FlightTimeTable flights = MatchSettings.flightTimes();
        String result = fill(shots, flights, launcher, false);
        while (opModeIsActive() && !finishNow) {
            double now = getRuntime();
            twoFingers(now);
            if (press(4, gamepad1.x)) { flights = MatchSettings.flightTimes(); result = fill(shots, flights, launcher, true); }
            TouchpadCall.Call call = PadSignals.read(calls, gamepad1, now);
            if (call != null && call.made()) break;
            telemetry.addLine("FLIGHT TIMES FROM PHYSICS (nothing moves)");
            telemetry.addLine(result);
            telemetry.addData("Pollen", flights.describe(BallType.POLLEN));
            telemetry.addData("Nectar", flights.describe(BallType.NECTAR));
            telemetry.addData("Hood stops", launcher == null ? "NOT measured (Setup 3 Create): rough wheel estimate only" : "measured: launch angle used");
            telemetry.addLine("Click = next step. Square = replace every row with physics.");
            telemetry.update();
        }
    }

    private String fill(ShotTable shots, FlightTimeTable flights, LauncherSetup launcher, boolean replace) {
        StringBuilder b = new StringBuilder();
        int n = 0;
        for (BallType t : new BallType[]{BallType.POLLEN, BallType.NECTAR}) {
            List<FlightPhysics.Estimate> e = FlightPhysics.fill(shots, t, flights, launcher, replace);
            n += e.size();
            if (!e.isEmpty()) b.append(t).append(": ").append(e.get(0).describe()).append(" .. ").append(e.get(e.size() - 1).describe()).append(". ");
        }
        if (n == 0) return shots.size(BallType.POLLEN) + shots.size(BallType.NECTAR) == 0 ? "NO SHOT TABLE: do the stationary shots first." : "Nothing new to fill (rows already there).";
        boolean ok = MatchSettings.saveFlightTimes(flights);
        if (ok) { doneSeen = true; note = n + " rows from physics"; }
        return (ok ? "SAVED " : "SAVE FAILED: " + BringUpStorage.lastError() + " ") + n + " rows. " + b;
    }

    /** The match TeleOp with moving shots on for this run only; touchpad calls teach the lead. */
    private void movingStep() {
        MatchSettings settings = MatchSettings.load();
        LeadLearner learner = new LeadLearner(new LeadLearner.Config(), settings.leadScale);
        if (MatchSettings.flightTimes().size() == 0) fill(MatchSettings.shots(), MatchSettings.flightTimes(), BringUpStorage.launcher(), false);
        TuneSession.learnMovingShots(25);
        BioBuzzMatchTeleOp tele = new BioBuzzMatchTeleOp();
        tele.hardwareMap = hardwareMap; tele.telemetry = telemetry; tele.gamepad1 = gamepad1; tele.gamepad2 = gamepad2;
        LeadLearner.Shot pending = null;
        double pendingAt = -1, triangleSince = Double.NaN;
        String said = "";
        int seen = 0;
        boolean running = false;
        try {
            tele.init();
            while (opModeIsActive() && !finishNow && !running) {
                tele.gamepad1 = gamepad1; tele.gamepad2 = gamepad2;
                tele.init_loop();
                double now = getRuntime();
                twoFingers(now);
                TouchpadCall.Call c = PadSignals.read(calls, gamepad1, now);
                if (c != null && c.made()) running = true;
                telemetry.addLine("MOVING SHOTS: click the touchpad to drive. Moving shots are ON for this run only.");
                if (!MatchSetup.picked()) telemetry.addLine("Alliance NOT picked: stop, pick it in this OpMode's INIT (Create+Square/Circle).");
                telemetry.update();
            }
            if (!running) return;
            tele.start();
            while (opModeIsActive() && !finishNow) {
                double now = getRuntime();
                tele.gamepad1 = gamepad1; tele.gamepad2 = gamepad2;
                tele.loop();
                twoFingers(now);
                if (tele.releaseCount() != seen) {
                    seen = tele.releaseCount();
                    double[] r = tele.lastRelease();
                    if (r != null) { pending = new LeadLearner.Shot(r[1], r[2], r[3]); pending.distanceIn = r[4]; pendingAt = now; }
                }
                if (pending != null && now - pendingAt > 15) pending = null;
                TouchpadCall.Call c = PadSignals.read(calls, gamepad1, now);
                if (c == null) c = PadSignals.read(calls2, gamepad2, now);
                if (c != null && pending != null) {
                    said = learner.record(pending, c);
                    tele.liveLeadScale(learner.scale());
                    pending = null;
                    signals.show(gamepad1, PadSignals.State.RECORDED, now);
                } else if (c != null) said = "no ball fired since the last call";
                signals.show(gamepad1, pending != null ? PadSignals.State.WAITING_CALL : PadSignals.State.READY, now);
                if (learner.settled() && Double.isNaN(doneAt)) { doneSeen = true; doneAt = now; signals.show(gamepad1, PadSignals.State.DONE, now); }
                telemetry.addData("LEAD", "%.2f (step %.2f, %d calls, %d from motion)%s", learner.scale(), learner.step(), learner.calls(), learner.motionCalls(),
                        learner.settled() ? "  SETTLED: two fingers 1 s to keep it" : "");
                telemetry.addData("Hits by speed", learner.bands());
                if (pending != null) telemetry.addData("CALL IT", "%.0f in/s: click = made, swipe = the miss", pending.speed());
                if (!said.isEmpty()) telemetry.addData("Last call", said);
                telemetry.update();
            }
            if (!opModeIsActive()) return;
            // Keep the result: the lead always (it only matters with moving shots on); moving shots on only by choice.
            if (learner.calls() > 0) {
                MatchSettings s = MatchSettings.load();
                s.leadScale = learner.scale();
                boolean saved = s.save();
                double fastest = learner.fastestGood(4, 0.75);
                note = String.format(Locale.US, "lead %.2f, %s", learner.scale(), learner.bands());
                doneSeen = learner.motionCalls() >= 3;
                finishNow = false;
                while (opModeIsActive() && !finishNow) {
                    double now = getRuntime();
                    twoFingers(now);
                    if (gamepad1.y) { if (Double.isNaN(triangleSince)) triangleSince = now; } else triangleSince = Double.NaN;
                    if (Double.isFinite(triangleSince) && now - triangleSince > 1 && Double.isFinite(fastest) && !s.movingShots) {
                        s.movingShots = true; s.maxMovingShotInPerSec = fastest;
                        said = s.save() ? String.format(Locale.US, "MOVING SHOTS ON up to %.0f in/s (saved)", fastest) : "SAVE FAILED: " + BringUpStorage.lastError();
                    }
                    TouchpadCall.Call c = PadSignals.read(calls, gamepad1, now);
                    if (c != null && c.made()) break;
                    telemetry.addLine(saved ? String.format(Locale.US, "LEAD %.2f SAVED.", learner.scale()) : "LEAD NOT SAVED: " + BringUpStorage.lastError());
                    telemetry.addData("Hits by speed", learner.bands());
                    telemetry.addData("Moving shots", s.movingShots ? String.format(Locale.US, "ON up to %.0f in/s", s.maxMovingShotInPerSec)
                            : Double.isFinite(fastest) ? String.format(Locale.US, "OFF. HOLD Triangle 1 s = ON up to %.0f in/s (3 of 4 made there)", fastest)
                            : "OFF (not enough made yet: need 4+ shots and 3 of 4 made in the slowest band)");
                    if (!said.isEmpty()) telemetry.addLine(said);
                    telemetry.addLine("Click = next.");
                    telemetry.update();
                }
            }
        } catch (RuntimeException e) {
            note = "stopped with an error: " + e.getMessage();
            doneSeen = false;
        } finally {
            try { tele.stop(); } catch (RuntimeException ignored) { }
            TuneSession.clear();
        }
    }

    private final TouchpadCall calls2 = new TouchpadCall(PadSignals.savedConfig());

    private void allDone() {
        signals.show(gamepad1, PadSignals.State.DONE, getRuntime());
        while (opModeIsActive()) {
            telemetry.addLine("ALL TUNING DONE.");
            for (int i = 0; i < IDS.length; i++) telemetry.addLine(String.format(Locale.US, "%d %s: %s", i + 1, TITLES[i], progress.describe(IDS[i])));
            telemetry.addLine("Then: Pre-Match Check, and a practice match in BIOBUZZ Match.");
            telemetry.update();
            idle();
        }
    }

    // ---------------------------------------------------------------- the host side

    @Override public boolean stepStarted() {
        double now = getRuntime();
        twoFingers(now);
        TouchpadCall.Call c = PadSignals.read(calls, gamepad1, now);
        if (c != null && c.made()) { clickedToStart = true; header(current, "two fingers 1 s = finish/skip"); }
        return clickedToStart && opModeIsActive();
    }

    @Override public boolean stepActive() {
        if (!opModeIsActive() || finishNow) return false;
        double now = getRuntime();
        twoFingers(now);
        if (now - lastCheck > 0.5) {
            lastCheck = now;
            if (!doneSeen && saved(current)) {
                doneSeen = true; doneAt = now;
                header(current, "SAVED: next step in 5 s. Click the touchpad to stay here.");
                signals.show(gamepad1, PadSignals.State.DONE, now);
            }
        }
        if (Double.isFinite(doneAt)) {
            if (gamepad1.touchpad) { doneAt = Double.NaN; header(current, "staying. Two fingers 1 s = next step"); }
            else if (now - doneAt > 5) return false;
        }
        return true;
    }

    @Override public boolean stepStopped() { return !opModeIsActive() || finishNow; }

    @Override public double runtime() { return getRuntime(); }

    @Override public Gamepad pad1() { return gamepad1; }

    @Override public Gamepad pad2() { return gamepad2; }

    /** Two fingers on the touchpad for 1 s: finish the step. */
    private void twoFingers(double now) {
        if (gamepad1.touchpad_finger_1 && gamepad1.touchpad_finger_2) {
            if (Double.isNaN(twoFingerSince)) twoFingerSince = now;
            if (now - twoFingerSince >= 1) { finishNow = true; gamepad1.rumbleBlips(1); twoFingerSince = Double.POSITIVE_INFINITY; }
        } else twoFingerSince = Double.NaN;
    }

    private void header(int i, String what) {
        try {
            telemetry.log().clear();
            telemetry.log().add(String.format(Locale.US, "TUNE %d/%d %s: %s", i + 1, IDS.length, TITLES[i], what));
            telemetry.log().add(HOW[i]);
        } catch (RuntimeException ignored) { }
    }

    // ---------------------------------------------------------------- done checks

    /** Already saved and OK before this run (the step is skipped unless picked for a redo). */
    private boolean[] savedOk() {
        boolean[] ok = new boolean[IDS.length];
        try {
            TurretSetup t = MatchSettings.turretSetup();
            ok[2] = t.limitsVerified && Double.isFinite(t.physicalMinDeg) && Double.isFinite(t.physicalMaxDeg);
        } catch (RuntimeException ignored) { }
        try {
            IntakeDipCounter.Config c = IntakeDipCounter.Config.fromText(BringUpStorage.read(IntakeDipCounter.FILE));
            ok[5] = c.enabled && c.tuned && c.problems().isEmpty();
        } catch (RuntimeException ignored) { }
        if (optionalSkip(5)) ok[5] = true;   // optional: the robot runs fine without a ball count
        try { ok[6] = MatchSettings.hive().problems().isEmpty(); } catch (RuntimeException ignored) { }
        try { ok[8] = MatchSettings.flightTimes().size(BallType.POLLEN) > 0; } catch (RuntimeException ignored) { }
        ok[0] = progress.padChecked;
        return ok;
    }

    /**
     * The ball counter needs the intake (or transfer) motor's encoder, and the robot works without a count, so the step
     * only runs when picked (D-pad to it, Cross) or when a counter is already saved and needs a redo.
     */
    private boolean optionalSkip(int i) {
        if (!IDS[i].equals("counter")) return false;
        try {
            IntakeDipCounter.Config c = IntakeDipCounter.Config.fromText(BringUpStorage.read(IntakeDipCounter.FILE));
            return !(c.enabled && c.tuned);
        } catch (RuntimeException e) { return true; }
    }

    /** The step saved something during this run. */
    private boolean saved(int i) {
        switch (IDS[i]) {
            case "pidf": { double[] p = pidf(); return startPidf != null && p != null && (p[0] != startPidf[0] || p[1] != startPidf[1] || p[2] != startPidf[2]); }
            case "limits": {
                if (fileText(i).equals(startFile)) return false;
                TurretSetup t = MatchSettings.turretSetup();
                return t.limitsVerified;
            }
            case "counter": {
                if (fileText(i).equals(startFile)) return false;
                IntakeDipCounter.Config c = IntakeDipCounter.Config.fromText(BringUpStorage.read(IntakeDipCounter.FILE));
                return c.tuned;
            }
            case "shots": return false;   // finished by the driver (two fingers) when the distances are covered
            default: return !fileText(i).equals(startFile);
        }
    }

    private String fileText(int i) {
        String f;
        switch (IDS[i]) {
            case "limits": case "sysid": f = TurretSetup.FILE; break;
            case "feed": f = MechanismProfiles.FILE; break;
            case "counter": f = IntakeDipCounter.FILE; break;
            case "camera": f = HiveCalibration.FILE; break;
            case "shots": f = org.firstinspires.ftc.teamcode.scoring.ShotSurface.FILE; break;
            default: return "";
        }
        String t = BringUpStorage.read(f);
        return t == null ? "" : t;
    }

    private static double[] pidf() {
        try { ShooterCalibrationStorage.Data d = ShooterCalibrationStorage.load(); return new double[]{d.p, d.i, d.f}; }
        catch (RuntimeException e) { return null; }
    }

    private void save() { BringUpStorage.write(TuneProgress.FILE, progress.toText()); }

    private boolean press(int i, boolean b) { boolean p = b && !was[i]; was[i] = b; return p; }
}
