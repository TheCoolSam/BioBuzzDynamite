package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;

import org.firstinspires.ftc.teamcode.turret.CrTurretCalibrator;
import org.firstinspires.ftc.teamcode.turret.CrTurretController;
import org.firstinspires.ftc.teamcode.turret.TurretLimitFinder;
import org.firstinspires.ftc.teamcode.turret.TurretCap;
import org.firstinspires.ftc.teamcode.turret.TurretSetup;
import org.firstinspires.ftc.teamcode.turret.feedback.AbsoluteEncoderFeedback;
import org.firstinspires.ftc.teamcode.turret.feedback.TurretMeasurement;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Setup 4b: CR turret (Axon in continuous mode, about 250 deg of turret). Picks the feedback backend and MEASURES
 * everything the match code needs; nothing is assumed. Robot on blocks, turret free, cables free. Gamepad 1.
 *
 * <p>L1/R1 change step. <b>Create (Share) = EMERGENCY STOP</b> at any time (again to release). Options saves.
 * <ol>
 *   <li>BACKEND: D-pad up/down picks positional / Axon CR + 4th wire / Axon CR + AndyMark; D-pad left/right the
 *       AndyMark mode; Triangle the Axon cross-check.</li>
 *   <li>BAND: the feedback voltage range of one full turn. Hold R2 to spin slowly (Axon) or turn the encoder by
 *       hand off the robot (AndyMark at 1:1 cannot make a full turn on the robot). Cross keeps it.</li>
 *   <li>NEUTRAL: Cross ramps the power each way until it just moves: neutral offset and friction.</li>
 *   <li>DIRECTION: hold R2 (small + power), release, then Cross = it turned LEFT, Circle = it turned RIGHT.</li>
 *   <li>ZERO: left stick jogs; on the centre mark press Triangle.</li>
 *   <li>RATIO: D-pad up/down sets the mark angle (LEFT +); jog to that mark, press Cross.</li>
 *   <li>LIMITS: HOLD R2 and the turret creeps LEFT until it stops by itself (hard stop or tight cable) and backs off a
 *       little; HOLD L2 the same to the RIGHT. Letting go cuts the power at once. It never goes past the turret cap (100 deg by default, battery on the turret). Or jog
 *       slowly by hand: Square = left end, Circle = right end. The match code keeps 8 deg inside the saved ends.</li>
 *   <li>VERIFY: Cross runs the closed loop through 0, +30, 0, -30, 0, near each limit, 0 and reports the error
 *       and how well it comes back to 0 (repeatability).</li>
 * </ol>
 */
@TeleOp(name = "Setup 4b: CR Turret (250 deg)", group = "Setup")
public final class CrTurretSetupOpMode extends HostedOpMode {
    private static final String[] STEPS = {"1 BACKEND", "2 BAND", "3 NEUTRAL", "4 DIRECTION", "5 ZERO", "6 RATIO", "7 LIMITS", "8 VERIFY"};
    private static final double JOG_POWER = 0.25;

    private TurretSetup setup;
    private CRServo cr;
    private AnalogInput axonIn, encIn;
    private DcMotorEx quad;
    private int step;
    /** Step shown first (Tune: Everything opens ZERO when direction and ratio are already measured). */
    int startStep;
    private boolean estop;
    private String msg = "";
    private final boolean[] was = new boolean[20];

    private final CrTurretCalibrator.Unwrap unwrap = new CrTurretCalibrator.Unwrap();
    private CrTurretCalibrator.Band band = new CrTurretCalibrator.Band();
    private CrTurretCalibrator.Breakaway breakaway;
    private double zeroTurns = Double.NaN, dirStartTurns = Double.NaN, dirMoved = Double.NaN, markDeg = 90;
    /** Each sensor's own reading, unwrapped separately, so every sign is measured on its own signal. */
    private final CrTurretCalibrator.Unwrap unwrapAxonRaw = new CrTurretCalibrator.Unwrap(), unwrapEncRaw = new CrTurretCalibrator.Unwrap();
    private double axonRawTurns = Double.NaN, encRawTurns = Double.NaN, quadRaw = Double.NaN;
    private double[] dirStartRaw, dirMovedRaw;
    /** Setup never drives past this, even before the limits are measured (rear sector protection), deg. */
    public static final double SETUP_HARD_CAP_DEG = 135;
    private double lastAngle = Double.NaN, lastSec = Double.NaN, vel;
    private boolean awaitingDirAnswer;
    private final List<String> verifyLog = new ArrayList<String>();

    @Override
    public void runOpMode() {
        org.firstinspires.ftc.teamcode.robot.BulkReads.auto(hardwareMap);   // one bulk read per hub, refreshed automatically
        MatchSettings.load();   // applies the saved turret cap
        setup = TurretSetup.fromText(BringUpStorage.read(TurretSetup.FILE));
        if (setup.revision != TurretSetup.REVISION) setup = new TurretSetup();
        mapHardware();
        while (!started() && !stopped()) {
            telemetry.addLine("Setup 4b: CR turret. Robot on blocks, turret free, cables free. START, then L1/R1 change step.");
            telemetry.addLine("Create = EMERGENCY STOP at any time. Options = save.");
            telemetry.addData("Saved", setup.toString());
            devices();
            telemetry.update();
        }
        if (cr instanceof PwmControl) ((PwmControl) cr).setPwmEnable();
        step = Math.max(0, Math.min(STEPS.length - 1, startStep));
        double prev = getRuntime();
        while (active()) {
            double now = getRuntime(), dt = Math.max(0.001, now - prev);
            prev = now;
            if (press(0, g1().left_bumper)) { step = (step + STEPS.length - 1) % STEPS.length; leaveStep(); }
            if (press(1, g1().right_bumper)) { step = (step + 1) % STEPS.length; leaveStep(); }
            if (press(2, g1().back)) { estop = !estop; msg = estop ? "EMERGENCY STOP: Create again to release" : "released"; }
            if (press(3, g1().options)) msg = BringUpStorage.write(TurretSetup.FILE, setup.toText()) ? "SAVED" : "SAVE FAILED: " + BringUpStorage.lastError();

            double turns = readTurns();
            readRaw();
            double angle = angle(turns);
            if (Double.isFinite(angle) && Double.isFinite(lastAngle) && now > lastSec) vel += Math.min(1, (now - lastSec) / 0.04) * ((angle - lastAngle) / (now - lastSec) - vel);
            lastAngle = angle; lastSec = now;

            telemetry.addLine("=== " + STEPS[step] + " ===  (L1/R1: step, Create: E-STOP, Options: save)");
            telemetry.addData("Sensor", "%.4f turns | %s", turns, Double.isFinite(angle) ? String.format(Locale.US, "turret %.1f deg (+ = LEFT), %.0f deg/s", angle, vel) : "angle not known yet (needs band, direction, zero, ratio)");
            double power = 0;
            if (!estop && cr != null) {
                switch (step) {
                    case 0: backendStep(); break;
                    case 1: power = bandStep(); break;
                    case 2: power = neutralStep(turns, dt); break;
                    case 3: power = directionStep(turns); break;
                    case 4: power = zeroStep(turns); break;
                    case 5: power = ratioStep(turns); break;
                    case 6: power = limitsStep(angle); break;
                    default: power = verifyStep(angle, now, dt); break;
                }
            } else if (cr == null) telemetry.addLine("No CR servo \"" + setup.servoName + "\": configure it as a Continuous Rotation Servo.");
            power = limitGuard(power, angle);
            if (cr != null) cr.setPower(estop ? 0 : Math.max(-1, Math.min(1, power)));
            if (estop) telemetry.addLine("*** EMERGENCY STOP: turret power off ***");
            telemetry.addData("Still needed", setup.problems().isEmpty() ? "nothing: Options to save" : setup.problems().toString());
            telemetry.addData("Turret cap", TurretCap.describe());
            if (!msg.isEmpty()) telemetry.addData("Last", msg);
            telemetry.update();
        }
        if (cr != null) cr.setPower(0);
    }

    private void mapHardware() {
        cr = null; axonIn = encIn = null; quad = null;
        try {
            cr = hardwareMap.get(CRServo.class, setup.servoName);
            cr.setDirection(setup.servoReversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            if (cr instanceof PwmControl) ((PwmControl) cr).setPwmRange(TurretSystem.AXON);
            cr.setPower(0);
        } catch (RuntimeException e) { cr = null; }
        try { axonIn = hardwareMap.get(AnalogInput.class, setup.axonFeedbackName); } catch (RuntimeException e) { axonIn = null; }
        try { encIn = hardwareMap.get(AnalogInput.class, setup.encoderAnalogName); } catch (RuntimeException e) { encIn = null; }
        try { quad = hardwareMap.get(DcMotorEx.class, setup.encoderQuadMotorName); quad.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); } catch (RuntimeException e) { quad = null; }
    }

    private void devices() {
        telemetry.addData("CR servo \"" + setup.servoName + "\"", cr == null ? "MISSING (must be Continuous Rotation)" : "ok");
        telemetry.addData((setup.countsOnPairedEncoder() ? "Turn-counting HexBore \"" : "Axon 4th wire \"") + setup.axonFeedbackName + "\"",
                axonIn == null ? "MISSING (Analog Input)" : String.format(Locale.US, "%.3f V", axonIn.getVoltage()));
        telemetry.addData("AndyMark analog \"" + setup.encoderAnalogName + "\"", encIn == null ? "missing" : String.format(Locale.US, "%.3f V", encIn.getVoltage()));
        telemetry.addData("AndyMark quadrature port \"" + setup.encoderQuadMotorName + "\"", quad == null ? "missing" : quad.getCurrentPosition() + " counts");
    }

    // ---------------------------------------------------------------- sensor
    private boolean usesAxon() { return setup.backend == TurretSetup.Backend.AXON_CR_ANALOG; }
    private boolean usesQuad() { return setup.backend == TurretSetup.Backend.AXON_CR_ANDYMARK && setup.encoder.usesQuadrature(); }

    /** Raw single-turn volts of the backend's analog sensor. */
    private double volts() {
        AnalogInput a = usesAxon() ? axonIn : encIn;
        try { return a == null ? Double.NaN : a.getVoltage(); } catch (RuntimeException e) { return Double.NaN; }
    }

    /** Sensor turns counted since START (shaft turns for the Axon, encoder turns for the AndyMark). */
    private double readTurns() {
        if (usesQuad()) {
            try { return quad == null ? Double.NaN : quad.getCurrentPosition() / setup.encoder.countsPerRev; } catch (RuntimeException e) { return Double.NaN; }
        }
        double lo = usesAxon() ? Math.min(setup.axon.voltsAtTurnStart, setup.axon.voltsAtTurnEnd) : setup.encoder.voltsMin;
        double hi = usesAxon() ? Math.max(setup.axon.voltsAtTurnStart, setup.axon.voltsAtTurnEnd) : setup.encoder.voltsMax;
        return unwrap.update(CrTurretCalibrator.fraction(volts(), lo, hi));
    }

    private void readRaw() {
        try { axonRawTurns = axonIn == null || !(setup.axon.voltsAtTurnEnd != setup.axon.voltsAtTurnStart) ? Double.NaN
                : unwrapAxonRaw.update(CrTurretCalibrator.fraction(axonIn.getVoltage(), Math.min(setup.axon.voltsAtTurnStart, setup.axon.voltsAtTurnEnd), Math.max(setup.axon.voltsAtTurnStart, setup.axon.voltsAtTurnEnd))); }
        catch (RuntimeException e) { axonRawTurns = Double.NaN; }
        try { encRawTurns = encIn == null || !(setup.encoder.voltsMax > setup.encoder.voltsMin) ? Double.NaN
                : unwrapEncRaw.update(CrTurretCalibrator.fraction(encIn.getVoltage(), setup.encoder.voltsMin, setup.encoder.voltsMax)); }
        catch (RuntimeException e) { encRawTurns = Double.NaN; }
        try { quadRaw = quad == null ? Double.NaN : quad.getCurrentPosition() / setup.encoder.countsPerRev; } catch (RuntimeException e) { quadRaw = Double.NaN; }
    }

    /**
     * Limits apply in setup too: with a known angle, power that pushes further out than the measured limits (or,
     * before they are measured, than +-{@value #SETUP_HARD_CAP_DEG} deg) is removed. Power back toward the centre is
     * always allowed.
     */
    private double limitGuard(double power, double angle) {
        if (!Double.isFinite(angle) || power == 0) return power;
        double push = power - setup.control.neutral;
        double cap = Math.min(SETUP_HARD_CAP_DEG, TurretCap.deg());   // battery on the turret
        double max = cap, min = -cap;
        if (setup.limitsVerified && step != 6) { max = Math.min(max, setup.physicalMaxDeg); min = Math.max(min, setup.physicalMinDeg); }
        if (angle >= max && push > 0 || angle <= min && push < 0) {
            telemetry.addLine(String.format(Locale.US, "LIMIT: %.0f deg reached, only power back toward the centre", angle));
            return setup.control.neutral;
        }
        return power;
    }

    private int sensorSign() { return usesAxon() ? setup.axon.sign : usesQuad() ? setup.encoder.quadSign : setup.encoder.sign; }
    private double ratio() { return usesAxon() ? setup.axon.servoTurnsPerTurretTurn : setup.encoder.encoderTurnsPerTurretTurn; }

    private double angle(double turns) {
        if (!setup.directionVerified || !setup.ratioVerified || Double.isNaN(zeroTurns) || !(ratio() > 0)) return Double.NaN;
        return sensorSign() * (turns - zeroTurns) / ratio() * 360;
    }

    private void leaveStep() { breakaway = null; awaitingDirAnswer = false; verify = -1; finder.abort(); }

    // ---------------------------------------------------------------- steps
    private void backendStep() {
        TurretSetup.Backend[] all = TurretSetup.Backend.values();
        int i = setup.backend.ordinal();
        if (press(4, g1().dpad_up)) i = (i + 1) % all.length;
        if (press(5, g1().dpad_down)) i = (i + all.length - 1) % all.length;
        if (all[i] != setup.backend) { setup.backend = all[i]; unwrap.reset(); zeroTurns = Double.NaN; }
        AbsoluteEncoderFeedback.Mode[] modes = AbsoluteEncoderFeedback.Mode.values();
        if (press(6, g1().dpad_right)) { setup.encoder.mode = modes[(setup.encoder.mode.ordinal() + 1) % modes.length]; unwrap.reset(); }
        if (press(7, g1().dpad_left)) { setup.encoder.mode = modes[(setup.encoder.mode.ordinal() + modes.length - 1) % modes.length]; unwrap.reset(); }
        if (press(8, g1().y)) setup.crossCheckAxon = !setup.crossCheckAxon;
        telemetry.addData("Backend (D-pad up/down)", "%s: %s", setup.backend, setup.describe());
        if (setup.backend == TurretSetup.Backend.AXON_CR_ANDYMARK) {
            telemetry.addData("AndyMark mode (D-pad left/right)", setup.encoder.mode);
            telemetry.addData("Axon cross-check (Triangle)", setup.crossCheckAxon ? "ON (needs the Axon steps too)" : "off");
        }
        if (setup.backend == TurretSetup.Backend.POSITIONAL_SERVO) telemetry.addLine("Positional servo: use Setup 4 instead. Options saves this choice.");
        devices();
    }

    private double bandStep() {
        if (usesQuad() && setup.encoder.mode == AbsoluteEncoderFeedback.Mode.QUADRATURE) { telemetry.addLine("Quadrature only: no analog band needed. Next step."); return 0; }
        band.add(volts());
        telemetry.addData("Band", band.describe());
        telemetry.addLine(usesAxon() ? (setup.countsOnPairedEncoder() ? "Hold R2: the turret turns slowly (one HexBore turn = about 90 deg of turret at 4:1). Start at the centre, let go as soon as Band shows a wrap."
                        : "Hold R2: the turret turns slowly (one Axon turn = about 144 deg of turret). Start near the centre.")
                : "Take the AndyMark encoder off (or turn its shaft by hand) through at least one full turn.");
        telemetry.addLine("Cross keeps the band once it shows a wrap. Square starts again.");
        if (press(9, g1().x)) band = new CrTurretCalibrator.Band();
        if (press(10, g1().a)) {
            if (!band.complete()) msg = "no full turn seen yet";
            else if (usesAxon()) { setup.axon.voltsAtTurnStart = band.lo; setup.axon.voltsAtTurnEnd = band.hi; unwrap.reset(); msg = "Axon band kept: " + band.describe(); }
            else { setup.encoder.voltsMin = band.lo; setup.encoder.voltsMax = band.hi; unwrap.reset(); msg = "AndyMark band kept: " + band.describe(); }
        }
        return usesAxon() && g1().right_trigger > 0.3 ? 0.12 + setup.control.neutral : 0;
    }

    private double neutralStep(double turns, double dt) {
        telemetry.addLine("Cross: ramp the power each way until the turret just moves. Watch it; Create stops.");
        if (press(10, g1().a)) breakaway = new CrTurretCalibrator.Breakaway(0.04, 0.004, 0.4);
        if (breakaway == null) {
            telemetry.addData("Saved", "neutral %.3f, kS %.3f (%s)", setup.control.neutral, setup.control.kS, setup.neutralCalibrated ? "measured" : "NOT measured");
            return 0;
        }
        if (!Double.isFinite(turns)) { telemetry.addLine("No sensor reading: do BAND first."); return 0; }
        double p = breakaway.update(turns, dt);
        telemetry.addData("Ramp", breakaway.status);
        if (breakaway.done()) {
            setup.control.neutral = breakaway.neutral();
            setup.control.kS = Math.max(0, breakaway.kS());
            setup.neutralCalibrated = true;
            msg = String.format(Locale.US, "measured: moves at %+.3f / %+.3f -> neutral %.3f, kS %.3f", breakaway.plus, breakaway.minus, setup.control.neutral, setup.control.kS);
            breakaway = null;
        }
        return p;
    }

    private double directionStep(double turns) {
        telemetry.addLine("Hold R2: small + power. Release, then: Cross = it turned LEFT, Circle = it turned RIGHT.");
        boolean r2 = g1().right_trigger > 0.3;
        if (r2 && Double.isNaN(dirStartTurns)) { dirStartTurns = turns; dirStartRaw = new double[]{axonRawTurns, encRawTurns, quadRaw}; }
        if (!r2 && Double.isFinite(dirStartTurns)) {
            dirMoved = turns - dirStartTurns; dirStartTurns = Double.NaN; awaitingDirAnswer = Math.abs(dirMoved) > 0.003;
            dirMovedRaw = new double[]{axonRawTurns - dirStartRaw[0], encRawTurns - dirStartRaw[1], quadRaw - dirStartRaw[2]};
        }
        if (awaitingDirAnswer) {
            telemetry.addData("Sensor moved", "%+.4f turns", dirMoved);
            boolean left = press(10, g1().a), right = press(11, g1().b);
            if (left || right) {
                if (right) { setup.servoReversed = !setup.servoReversed; mapHardware(); }
                // After the flip, + power turns LEFT; the sensor sign is how it moved under LEFT.
                int sign = (left ? 1 : -1) * (dirMoved > 0 ? 1 : -1);
                int lr = left ? 1 : -1;
                String warn = "";
                // Each signal's sign from ITS OWN movement (an analog and a quadrature can be wired opposite ways).
                if ((usesAxon() || setup.crossCheckAxon) && dirMovedRaw != null && Math.abs(dirMovedRaw[0]) > 0.003) setup.axon.sign = lr * (dirMovedRaw[0] > 0 ? 1 : -1);
                else if (usesAxon()) setup.axon.sign = sign;
                if (setup.backend == TurretSetup.Backend.AXON_CR_ANDYMARK) {
                    if (setup.encoder.usesAnalog() && dirMovedRaw != null && Math.abs(dirMovedRaw[1]) > 0.003) setup.encoder.sign = lr * (dirMovedRaw[1] > 0 ? 1 : -1);
                    else if (setup.encoder.usesAnalog()) warn = "analog did not move: check its wiring, then repeat DIRECTION";
                    if (setup.encoder.usesQuadrature() && dirMovedRaw != null && Math.abs(dirMovedRaw[2]) > 0.003) setup.encoder.quadSign = lr * (dirMovedRaw[2] > 0 ? 1 : -1);
                    else if (setup.encoder.usesQuadrature()) warn = "quadrature did not move: check its wiring, then repeat DIRECTION";
                }
                setup.directionVerified = true;
                awaitingDirAnswer = false;
                msg = !warn.isEmpty() ? "NOT DONE: " + warn : String.format(Locale.US, "direction set: servo %s, signs axon %d / analog %d / quadrature %d. Hold R2 again: it must turn LEFT now.",
                        setup.servoReversed ? "reversed" : "forward", setup.axon.sign, setup.encoder.sign, setup.encoder.quadSign);
                if (!warn.isEmpty()) setup.directionVerified = false;
            }
        }
        return r2 ? setup.control.neutral + setup.control.kS + 0.06 : 0;
    }

    private double jog() {
        double x = -g1().left_stick_x;   // stick left = turret left (+)
        if (Math.abs(x) < 0.08) return 0;
        return setup.control.neutral + Math.signum(x) * setup.control.kS + x * JOG_POWER;
    }

    private double zeroStep(double turns) {
        telemetry.addLine("Left stick jogs. Put the turret exactly on its centre mark, press Triangle.");
        if (press(8, g1().y) && Double.isFinite(turns)) {
            zeroTurns = turns;
            double f = turns - Math.floor(turns);
            if (usesAxon()) setup.axonZeroShaftFraction = f;
            else if (setup.encoder.usesAnalog()) setup.encoder.zeroTurns = CrTurretCalibrator.fraction(volts(), setup.encoder.voltsMin, setup.encoder.voltsMax);
            msg = String.format(Locale.US, "centre recorded at %.4f", f);
        }
        return jog();
    }

    private double ratioStep(double turns) {
        if (press(4, g1().dpad_up)) markDeg += 15;
        if (press(5, g1().dpad_down)) markDeg -= 15;
        telemetry.addData("Mark (D-pad up/down)", "%.0f deg %s of centre", Math.abs(markDeg), markDeg >= 0 ? "LEFT" : "RIGHT");
        telemetry.addLine("ZERO first. Jog to that mark (draw it with a protractor), press Cross.");
        if (Double.isNaN(zeroTurns)) { telemetry.addLine("No centre recorded in this run: do ZERO."); return jog(); }
        double moved = turns - zeroTurns;
        telemetry.addData("Moved since centre", "%+.4f sensor turns", moved);
        if (press(10, g1().a)) {
            double r = CrTurretCalibrator.ratio(moved, markDeg);
            if (!Double.isFinite(r)) msg = "mark must be at least 30 deg away";
            else {
                if (usesAxon() || setup.crossCheckAxon) setup.axon.servoTurnsPerTurretTurn = r;
                if (setup.backend == TurretSetup.Backend.AXON_CR_ANDYMARK) setup.encoder.encoderTurnsPerTurretTurn = r;
                setup.ratioVerified = true;
                msg = String.format(Locale.US, "measured ratio %.3f sensor turns per turret turn%s", r, usesAxon() ? (setup.countsOnPairedEncoder() ? " (HexBore: about 4)" : " (80T/200T would be 2.5)") : "");
            }
        }
        return jog();
    }

    private final TurretLimitFinder finder = new TurretLimitFinder(new TurretLimitFinder.Config());

    private double limitsStep(double angle) {
        telemetry.addLine("AUTO: HOLD R2 = creep LEFT until it stops by itself, HOLD L2 = creep RIGHT. Let go = stop at once.");
        telemetry.addLine("By hand: jog SLOWLY (left stick) to the furthest SAFE point, Square = LEFT end, Circle = RIGHT end.");
        telemetry.addLine("Cable pulling? Let go, then Square/Circle takes that point as the end.");
        telemetry.addData("Recorded", "left %.1f, right %.1f (%s)", setup.physicalMaxDeg, setup.physicalMinDeg, setup.limitsVerified ? "verified" : "not yet");
        if (Double.isNaN(angle)) { finder.abort(); telemetry.addLine("Angle unknown: DIRECTION, ZERO and RATIO first."); return 0; }
        if (press(9, g1().x)) { finder.abort(); if (angle > 0) setup.physicalMaxDeg = angle; else msg = "the left end must be LEFT of centre (positive)"; }
        if (press(11, g1().b)) { finder.abort(); if (angle < 0) setup.physicalMinDeg = angle; else msg = "the right end must be RIGHT of centre (negative)"; }
        boolean r2 = g1().right_trigger > 0.3, l2 = g1().left_trigger > 0.3;
        double auto = Double.NaN;
        if (press(12, r2 ^ l2) && !finder.running()) {
            int dir = r2 ? 1 : -1;
            double ks = dir > 0 ? setup.control.kSLeft : setup.control.kSRight;
            finder.start(dir, angle, Double.isFinite(ks) ? ks : setup.control.kS, getRuntime());
        }
        if (finder.running()) {
            boolean held = finder.direction() > 0 ? r2 && !l2 : l2 && !r2;
            auto = setup.control.neutral + finder.update(getRuntime(), angle, held);
            if (Double.isFinite(finder.end())) {
                if (finder.direction() > 0) setup.physicalMaxDeg = finder.end(); else setup.physicalMinDeg = finder.end();
                msg = finder.describe() + (finder.direction() > 0 ? ". Now HOLD L2 for the right end." : ". Now HOLD R2 for the left end (if not done).");
            } else if (finder.state() == TurretLimitFinder.State.NOT_MOVING) msg = finder.describe();
        }
        telemetry.addData("Auto", finder.describe());
        setup.limitsVerified = Double.isFinite(setup.physicalMinDeg) && Double.isFinite(setup.physicalMaxDeg) && setup.physicalMinDeg < 0 && setup.physicalMaxDeg > 0;
        if (setup.limitsVerified) {
            setup.control.softMinDeg = setup.physicalMinDeg;
            setup.control.softMaxDeg = setup.physicalMaxDeg;
            setup.encoder.travelMinDeg = setup.physicalMinDeg;
            setup.encoder.travelMaxDeg = setup.physicalMaxDeg;
        }
        if (Double.isFinite(auto)) return auto;
        return 0.5 * jog();
    }

    // ---------------------------------------------------------------- verify
    private int verify = -1;
    private double[] targets;
    private double targetSince, onTargetSince;
    private CrTurretController controller;
    private final List<Double> zeros = new ArrayList<Double>();

    private double verifyStep(double angle, double now, double dt) {
        telemetry.addLine("Cross: closed-loop test 0, +30, 0, -30, 0, near each limit, 0. Create stops.");
        if (press(10, g1().a)) {
            if (Double.isNaN(angle)) { msg = "angle unknown: earlier steps first"; return 0; }
            CrTurretController.Config k = setup.effectiveControl();
            controller = new CrTurretController(k);
            targets = new double[]{0, 30, 0, -30, 0, k.softMaxDeg - 2, 0, k.softMinDeg + 2, 0};
            verify = 0; targetSince = now; onTargetSince = Double.NaN;
            verifyLog.clear(); zeros.clear();
        }
        for (String s : verifyLog) telemetry.addLine(s);
        if (verify < 0 || targets == null) return 0;
        if (verify >= targets.length) {
            double spread = CrTurretCalibrator.spread(zeros);
            telemetry.addData("Repeatability at 0", "%.2f deg spread over %d returns", spread, zeros.size());
            return 0;
        }
        double t = targets[verify];
        TurretMeasurement m = new TurretMeasurement(TurretMeasurement.Source.NONE, angle, vel, now, Double.isFinite(angle), true, Double.isFinite(angle) ? "" : "no angle");
        CrTurretController.Output o = controller.update(CrTurretController.Mode.POSITION, t, m, dt);
        telemetry.addData("Target", "%.1f deg | at %.1f | %s", t, angle, o.status);
        if (o.fault) { verifyLog.add("FAULT at target " + t + ": " + o.status); verify = targets.length; return 0; }
        if (o.onTarget) { if (Double.isNaN(onTargetSince)) onTargetSince = now; } else onTargetSince = Double.NaN;
        boolean settled = Double.isFinite(onTargetSince) && now - onTargetSince > 0.5, timeout = now - targetSince > 4;
        if (settled || timeout) {
            verifyLog.add(String.format(Locale.US, "%+.0f deg: reached %.2f (error %.2f)%s", t, angle, angle - t, timeout && !settled ? " TIMEOUT" : ""));
            if (t == 0) zeros.add(angle);
            verify++; targetSince = now; onTargetSince = Double.NaN;
        }
        return o.power;
    }

    private boolean press(int i, boolean now) { boolean p = now && !was[i]; was[i] = now; return p; }
}
