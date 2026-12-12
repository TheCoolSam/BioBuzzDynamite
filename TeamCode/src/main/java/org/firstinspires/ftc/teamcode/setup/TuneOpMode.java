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
 * = alliance BLUE / RED (for the shots step). Pollen only, no moving shots (see match/GameScope).
 */
@TeleOp(name = "Tune: Everything (2 h)", group = "Setup")
public final class TuneOpMode extends LinearOpMode implements HostedOpMode.Host {
    // Pollen only, no shooting while moving (match/GameScope): the flight-time and moving-shot steps are gone.
    static final String[] IDS = {"pad", "drive", "pidf", "limits", "sysid", "feed", "counter", "camera", "shots"};
    static final String[] TITLES = {
            "Touchpad check", "Wheel directions (drive motors)", "Flywheel speed control (self-tunes)", "Turret setup (4b): direction, centre, limits",
            "Turret smoothness (4c, recommended)", "Intake + transfer + feeder (7)", "Ball counter (optional)",
            "Camera + HIVE (6)", "Pollen shots (8)"};
    static final int[] MINUTES = {1, 3, 5, 15, 10, 10, 8, 15, 35};
    /** What the step is for, in one line. */
    static final String[] WHY = {
            "Teaches the code which way your touchpad swipes go (you use swipes to call shots later).",
            "Makes every drive wheel spin the right way. Saved once, used by BIOBUZZ Match, the autos and Pedro.",
            "Makes the flywheel hold its speed so every shot leaves the same way.",
            "Teaches the turret which way is left, where the centre is, and how far it may turn.",
            "Measures how the turret speeds up and stops, so it aims without shaking.",
            "Checks intake, transfer and feeder spin the right way and sets their power.",
            "Counts balls from the intake motor. The robot works fine without it: two fingers 1 s skips it.",
            "Tells the code where the Limelight sits on the turret, so distances to the HIVE are right.",
            "Shoots pollen from 3-5 distances and saves the speed + hood that score at each one."};
    /** What must be true before starting. */
    static final String[] NEED = {
            "Just the PS5 controller.",
            "Robot ON BLOCKS (all four wheels off the floor), config checked with Setup 1 (no FAIL).",
            "Robot still, nothing touching the flywheel, battery over 12.5 V.",
            "Robot ON BLOCKS (wheels off the floor), turret free, cables free. Pinion configured as CONTINUOUS ROTATION servo.",
            "Robot on blocks, turret setup (step 4) done.",
            "Robot on blocks, a few pollen balls.",
            "The counted motor's encoder cable plugged in, a few pollen balls.",
            "Robot on the field (or a HIVE / AprilTag in view), a tape measure.",
            "Robot on the field, alliance picked, 5+ pollen balls, someone to watch where each ball lands."};
    /** How you know it worked. */
    static final String[] DONE_WHEN = {
            "The screen says 'touchpad ok'.",
            "All four wheels answered, the last check rolls all four forward, the screen says SAVED.",
            "The screen says SAVED (about a minute). Purple light + 2 rumbles.",
            "'Still needed' says nothing, VERIFY comes back to 0, Options says SAVED.",
            "Options says it saved (only saves if it is better).",
            "Options says SAVED after all three are tuned.",
            "Options says SAVED.",
            "Options says SAVED.",
            "3+ distances have made shots, Options twice saves the table. Two fingers 1 s when finished."};
    static final String[] HOW = {
            "Swipe UP once, then RIGHT once, then click (press the touchpad down).",
            "Click the touchpad to start. One wheel spins at a time. CROSS = it rolled FORWARD, CIRCLE = BACKWARD (it gets flipped), "
                    + "TRIANGLE = spin it again, SQUARE = a DIFFERENT wheel moved (then D-pad picks which one).",
            "Cross starts the self-tune (about a minute). It saves itself. Do not touch the flywheel.",
            "L1/R1 changes step. 1 BACKEND: D-pad until it says 'Axon CR + HexBore'. 2 BAND: hold R2 until it wraps, Cross. "
                    + "3 NEUTRAL: Cross. 4 DIRECTION: hold R2, let go, Cross if it turned LEFT / Circle if RIGHT. 5 ZERO: stick to the centre mark, Triangle. "
                    + "6 RATIO: stick to the 90 deg mark, Cross. 7 LIMITS: HOLD R2, then HOLD L2. 8 VERIFY: Cross. Options saves. Create = emergency stop.",
            "Hold Cross to measure, then hold Square to compare. Options saves if better.",
            "Follow the screen; Options saves when all three are tuned.",
            "Pick the motor, empty run (Square), ball run (Cross), Triangle, Options saves.",
            "Follow the screen; Options saves.",
            "Drive to a spot, STOP. L1 loads a ball, R2 fires. Then click the touchpad = MADE, or swipe the way it missed "
                    + "(up long, down short, left, right). 3 shots per spot, then move. Options twice saves the table."};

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
            telemetry.addLine("TUNE: EVERYTHING - the guided tutorial. It does each step in order and skips what is already saved.");
            telemetry.addLine("HOW IT WORKS: press START (play button). Each step shows WHY / YOU NEED / HOW / DONE WHEN at the bottom.");
            telemetry.addLine("Click the touchpad (press it down) to begin a step. Two fingers on the touchpad for 1 s = finish or skip it.");
            telemetry.addLine("Want to redo a step that is already saved? D-pad to it, press Cross (shows REDO). Square = forget it.");
            telemetry.addLine("Pick the alliance NOW for the shots step: Create+Square = BLUE, Create+Circle = RED.");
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
            case "drive": driveStep(); break;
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

    /**
     * Wheel directions: robot on blocks, one wheel at a time with the SAVED direction; the driver says which way it went.
     * Saves under the same keys DriveDirections reads (BIOBUZZ Match, autos, Pedro). A name on the wrong port is reported
     * and nothing is saved until the configuration is fixed.
     */
    private void driveStep() {
        final double POWER = 0.3, SPIN_SEC = 1.2, NOTICE_SEC = 1.0;
        com.qualcomm.robotcore.hardware.DcMotor[] m = new com.qualcomm.robotcore.hardware.DcMotor[4];
        StringBuilder missing = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            try {
                m[i] = hardwareMap.get(com.qualcomm.robotcore.hardware.DcMotor.class, DriveDirectionCheck.NAMES[i]);
                m[i].setMode(com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                m[i].setZeroPowerBehavior(com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE);
                m[i].setPower(0);
            } catch (RuntimeException e) { missing.append(missing.length() > 0 ? ", " : "").append(DriveDirectionCheck.NAMES[i]); }
        }
        DriveDirectionCheck chk = new DriveDirectionCheck(DriveDirections.reversed());
        // 0 wait for click, 1 notice, 2 spinning, 3 ask, 4 which wheel moved, 5 final notice, 6 final spin, 7 final ask, 8 saved
        int phase = 0;
        double phaseAt = getRuntime();
        String msg = "";
        try {
            while (opModeIsActive() && !finishNow) {
                double now = getRuntime();
                twoFingers(now);
                TouchpadCall.Call call = PadSignals.read(calls, gamepad1, now);
                boolean cross = press(5, gamepad1.a), circle = press(6, gamepad1.b), tri = press(7, gamepad1.y), sq = press(8, gamepad1.x);
                boolean up = press(9, gamepad1.dpad_up), down = press(10, gamepad1.dpad_down), left = press(11, gamepad1.dpad_left), right = press(12, gamepad1.dpad_right);
                int w = Math.min(chk.current(), 3);
                telemetry.addLine("WHEEL DIRECTIONS (robot ON BLOCKS, wheels off the floor)");
                if (missing.length() > 0) {
                    telemetry.addLine("MISSING in the config: " + missing + ". Run Setup 1 (Cross), fix the config, then redo this step.");
                    telemetry.addLine("Two fingers on the touchpad 1 s = leave this step.");
                    telemetry.update();
                    continue;
                }
                switch (phase) {
                    case 0:
                        telemetry.addLine("FORWARD = the wheel would drive the robot forward: on blocks, the TOP of the wheel moves toward the FRONT of the robot.");
                        telemetry.addLine(">>> Click the touchpad to start. <<<");
                        if (call != null && call.made()) { phase = 1; phaseAt = now; }
                        break;
                    case 1:
                        telemetry.addLine(String.format(Locale.US, ">>> NEXT: the %s wheel ('%s') spins in a moment. Watch it. <<<", DriveDirectionCheck.LABELS[w], DriveDirectionCheck.NAMES[w]));
                        if (now - phaseAt > NOTICE_SEC) { phase = 2; phaseAt = now; }
                        break;
                    case 2:
                        telemetry.addLine(String.format(Locale.US, ">>> SPINNING: %s wheel ('%s') <<<", DriveDirectionCheck.LABELS[w], DriveDirectionCheck.NAMES[w]));
                        m[w].setDirection(chk.reversed(w) ? com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE : com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD);
                        m[w].setPower(POWER);
                        if (now - phaseAt > SPIN_SEC) { m[w].setPower(0); phase = 3; phaseAt = now; }
                        break;
                    case 3:
                        telemetry.addLine(String.format(Locale.US, "The %s wheel ('%s'): which way did it go?", DriveDirectionCheck.LABELS[w], DriveDirectionCheck.NAMES[w]));
                        telemetry.addLine("CROSS = FORWARD (right)   CIRCLE = BACKWARD (flip it)");
                        telemetry.addLine("TRIANGLE = spin it again   SQUARE = a DIFFERENT wheel moved");
                        if (cross) { chk.answer(DriveDirectionCheck.Answer.FORWARD); msg = DriveDirectionCheck.LABELS[w] + ": OK"; phase = chk.finished() ? 5 : 1; phaseAt = now; }
                        else if (circle) { chk.answer(DriveDirectionCheck.Answer.BACKWARD); msg = DriveDirectionCheck.LABELS[w] + ": FLIPPED"; phase = chk.finished() ? 5 : 1; phaseAt = now; }
                        else if (tri) { phase = 1; phaseAt = now; }
                        else if (sq) phase = 4;
                        break;
                    case 4: {
                        telemetry.addLine(String.format(Locale.US, "'%s' made a different wheel spin. Which wheel MOVED?", DriveDirectionCheck.NAMES[w]));
                        telemetry.addLine("D-pad UP = FRONT LEFT   RIGHT = FRONT RIGHT   LEFT = BACK LEFT   DOWN = BACK RIGHT   (Circle = back)");
                        int moved = up ? 0 : left ? 1 : right ? 2 : down ? 3 : -1;
                        if (circle) phase = 3;
                        else if (moved == w) { msg = "That IS the " + DriveDirectionCheck.LABELS[w] + " wheel: answer Cross or Circle"; phase = 3; }
                        else if (moved >= 0) { chk.otherWheel(moved); msg = "CONFIG SWAP noted for '" + DriveDirectionCheck.NAMES[w] + "'"; phase = chk.finished() ? 5 : 1; phaseAt = now; }
                        break;
                    }
                    case 5:
                        if (chk.configSwapped()) {
                            telemetry.addLine(">>> NOT SAVED: names are on the wrong ports in the robot config. <<<");
                            telemetry.addLine(chk.swapReport());
                            telemetry.addLine("Fix: Driver Hub menu > Configure Robot > Edit, swap those names, Save. Then STOP, INIT Tune: Everything, redo this step.");
                            telemetry.addLine("Two fingers on the touchpad 1 s = leave this step.");
                            break;
                        }
                        telemetry.addLine("Last check: ALL FOUR wheels spin together in a moment. All must roll FORWARD.");
                        if (now - phaseAt > NOTICE_SEC) { phase = 6; phaseAt = now; }
                        break;
                    case 6:
                        telemetry.addLine(">>> ALL FOUR SPINNING <<<");
                        for (int i = 0; i < 4; i++) {
                            m[i].setDirection(chk.reversed(i) ? com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE : com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD);
                            m[i].setPower(POWER);
                        }
                        if (now - phaseAt > SPIN_SEC) { for (com.qualcomm.robotcore.hardware.DcMotor x : m) x.setPower(0); phase = 7; }
                        break;
                    case 7:
                        telemetry.addLine("Did ALL FOUR roll FORWARD?  CROSS = yes, SAVE   CIRCLE = no, check each wheel again   TRIANGLE = spin all again");
                        if (cross && chk.canSave()) {
                            java.util.Map<String, String> all = org.firstinspires.ftc.teamcode.auto.SimpleAutoStorage.load();
                            boolean ok = org.firstinspires.ftc.teamcode.auto.SimpleAutoStorage.save(chk.putInto(all));
                            msg = ok ? "SAVED: " + chk.changes() : "SAVE FAILED: " + BringUpStorage.lastError();
                            if (ok) { doneSeen = true; note = "wheels " + chk.changes(); signals.show(gamepad1, PadSignals.State.DONE, now); phase = 8; phaseAt = now; }
                        } else if (circle) { chk.restart(); phase = 1; phaseAt = now; msg = "Checking each wheel again"; }
                        else if (tri) { phase = 5; phaseAt = now; }
                        break;
                    default:
                        telemetry.addLine("SAVED. BIOBUZZ Match, the autos and Pedro use these directions. Next step in 3 s.");
                        if (now - phaseAt > 3) return;
                }
                for (int i = 0; i < 4; i++)
                    telemetry.addData(DriveDirectionCheck.LABELS[i], "%s%s", chk.reversed(i) ? "REVERSE" : "FORWARD", i == w && !chk.finished() ? "  <- now" : "");
                if (!msg.isEmpty()) telemetry.addData("Last", msg);
                telemetry.update();
            }
        } finally {
            for (com.qualcomm.robotcore.hardware.DcMotor x : m) if (x != null) x.setPower(0);
        }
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

    private void allDone() {
        signals.show(gamepad1, PadSignals.State.DONE, getRuntime());
        while (opModeIsActive()) {
            telemetry.addLine("ALL TUNING DONE.");
            for (int i = 0; i < IDS.length; i++) telemetry.addLine(String.format(Locale.US, "%d %s: %s", i + 1, TITLES[i], progress.describe(IDS[i])));
            telemetry.addLine("NEXT: STOP this OpMode. Run 'Pre-Match Check', then a practice match in 'BIOBUZZ Match'.");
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
            telemetry.log().add(String.format(Locale.US, "STEP %d of %d: %s  >>> %s", i + 1, IDS.length, TITLES[i], what));
            telemetry.log().add("WHY: " + WHY[i]);
            telemetry.log().add("YOU NEED: " + NEED[i]);
            telemetry.log().add("HOW: " + HOW[i]);
            telemetry.log().add("DONE WHEN: " + DONE_WHEN[i]);
        } catch (RuntimeException ignored) { }
    }

    // ---------------------------------------------------------------- done checks

    /** Already saved and OK before this run (the step is skipped unless picked for a redo). */
    private boolean[] savedOk() {
        boolean[] ok = new boolean[IDS.length];
        try {
            TurretSetup t = MatchSettings.turretSetup();
            ok[idx("limits")] = t.limitsVerified && Double.isFinite(t.physicalMinDeg) && Double.isFinite(t.physicalMaxDeg);
        } catch (RuntimeException ignored) { }
        try {
            IntakeDipCounter.Config c = IntakeDipCounter.Config.fromText(BringUpStorage.read(IntakeDipCounter.FILE));
            ok[idx("counter")] = c.enabled && c.tuned && c.problems().isEmpty();
        } catch (RuntimeException ignored) { }
        if (optionalSkip(idx("counter"))) ok[idx("counter")] = true;   // optional: the robot runs fine without a ball count
        try { ok[idx("camera")] = MatchSettings.hive().problems().isEmpty(); } catch (RuntimeException ignored) { }
        ok[idx("pad")] = progress.padChecked;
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

    private static int idx(String id) {
        for (int i = 0; i < IDS.length; i++) if (IDS[i].equals(id)) return i;
        throw new IllegalArgumentException(id);
    }

    private boolean press(int i, boolean b) { boolean p = b && !was[i]; was[i] = b; return p; }
}
