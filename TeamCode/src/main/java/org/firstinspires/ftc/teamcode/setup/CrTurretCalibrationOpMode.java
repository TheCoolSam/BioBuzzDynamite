package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PwmControl;

import org.firstinspires.ftc.teamcode.turret.CrTurretDrive;
import org.firstinspires.ftc.teamcode.turret.EncoderTurretCalibration;
import org.firstinspires.ftc.teamcode.turret.PositionalTurretFeedback;
import org.firstinspires.ftc.teamcode.turret.TurretHardwareConfig;

import java.util.Locale;

/**
 * "Dec 8 CR Turret Cal (not used by Match)" (was "Setup 8: CR Turret Calibration" on Dec 8; renamed so it does not clash with "Setup 8: Shooter AutoTune").
 * BIOBUZZ Match and the autos take the turret from TurretSystem and Setup 4 / 4b / 4d, NOT from this file; only the
 * old MatchTurret tuning page reads it. CR turret + AndyMark absolute encoder. Gamepad 1. Robot ON BLOCKS, pinion meshed, cables free.
 * L1 / R1 change page. Nothing moves unless a button is HELD; let go and the turret stops.
 *
 * <ol>
 *   <li>LIVE: hold the right stick left/right to jog slowly (or turn the turret by hand). The volts must change
 *       smoothly. If they stay near 0, the encoder's signal is on the other channel of that analog port: change the
 *       port number of "turretEncoder" in the config.</li>
 *   <li>ZERO: turret straight ahead, Triangle. Best near 0.5 V; near 0 or 1 V means the encoder's jump is close to
 *       the travel: re-clock the encoder (turn it on its shaft before meshing) so straight is about half scale.</li>
 *   <li>DIRECTION: hold Cross. Short pulses each way show which power sign raises the volts.</li>
 *   <li>SCALE: jog to a known angle LEFT of straight (protractor). Share + D-pad up/down sets that angle. Cross.</li>
 *   <li>RANGE: jog slowly into each end of the travel (hard stop or cable limit). Square = end A, Circle = end B.
 *       The soft limits are 5 deg inside the ends.</li>
 *   <li>TUNE: hold Cross: steps 0 / +30 deg every 2 s. D-pad up/down kP, left/right friction power,
 *       Share + D-pad up/down max power.</li>
 *   <li>VERIFY: hold Cross: 0, +60, 0, -60, 0, and +/-120 if the limits allow. Triangle saves VERIFIED (after a
 *       passing run). Options saves unverified.</li>
 * </ol>
 */
// Hidden from the Driver Hub list (Dec 2026, easier tuning): Dec 8 path, not used by BIOBUZZ Match. Delete this line to show it again.
@com.qualcomm.robotcore.eventloop.opmode.Disabled
@TeleOp(name = "Dec 8 CR Turret Cal (not used by Match)", group = "Setup")
public final class CrTurretCalibrationOpMode extends LinearOpMode {
    private static final String[] STEPS = {"1 LIVE", "2 ZERO", "3 DIRECTION", "4 SCALE", "5 RANGE", "6 TUNE", "7 VERIFY"};
    private static final double JOG_POWER = 0.2, PULSE_POWER = 0.2, PULSE_SEC = 0.25, JUMP_VOLTS = 0.3;
    private static final double STEP_SETTLE_SEC = 2.5, END_MARGIN_DEG = 5;

    private final boolean[] was = new boolean[16];
    private EncoderTurretCalibration cal;
    private CRServo cr;
    private AnalogInput in;
    private int step;
    private String msg = "";

    // Direction test
    private int raisesWithPositive;   // +1: + power raises volts, -1: lowers, 0: unknown
    private double pulseStart = Double.NaN, pulseV0 = Double.NaN, pulseDv = Double.NaN;
    // Range: jump detection
    private double lastVolts = Double.NaN;
    private boolean jumpSeen;
    // Closed loop
    private PositionalTurretFeedback feedback;
    private final CrTurretDrive drive = new CrTurretDrive();
    private String calText = "";
    private double[] seq;
    private int seqIndex;
    private double seqStart = Double.NaN, worstSettle, worstOvershoot, peak;
    private boolean seqFailed, verifyPassed;

    @Override
    public void runOpMode() {
        org.firstinspires.ftc.teamcode.robot.BulkReads.auto(hardwareMap);   // one bulk read per hub, refreshed automatically
        try { cr = hardwareMap.get(CRServo.class, TurretHardwareConfig.SERVO_NAME); } catch (RuntimeException e) { cr = null; }
        try { in = hardwareMap.get(AnalogInput.class, MatchTurret.ENCODER_NAME); } catch (RuntimeException e) { in = null; }
        if (cr instanceof PwmControl) ((PwmControl) cr).setPwmRange(MatchTurret.AXON);
        MatchSettings.load();   // applies the saved turret cap
        cal = EncoderTurretCalibration.fromText(BringUpStorage.read(MatchTurret.ENCODER_FILE));
        if (cal.revision != EncoderTurretCalibration.REVISION) cal = new EncoderTurretCalibration();
        cal.verified = false;   // any change here needs a new VERIFY
        telemetry.addLine("Robot ON BLOCKS, pinion meshed, cables free. Nothing moves unless you HOLD a button.");
        telemetry.addData("CR servo \"" + TurretHardwareConfig.SERVO_NAME + "\"", cr == null ? "MISSING: config type must be Continuous Rotation Servo" : "ok");
        telemetry.addData("Encoder \"" + MatchTurret.ENCODER_NAME + "\"", in == null ? "MISSING: add an Analog Input (AndyMark encoder)" : String.format(Locale.US, "%.3f V", in.getVoltage()));
        telemetry.update();
        waitForStart();
        if (cr == null || in == null) {
            while (opModeIsActive()) { telemetry.addLine("CR servo or encoder missing: see INIT screen."); telemetry.update(); idle(); }
            return;
        }
        cr.setPower(0);
        while (opModeIsActive()) {
            double now = getRuntime();
            double v;
            try { v = in.getVoltage(); } catch (RuntimeException e) { v = Double.NaN; }
            if (press(0, gamepad1.left_bumper)) { step = (step + STEPS.length - 1) % STEPS.length; stopAll(); }
            if (press(1, gamepad1.right_bumper)) { step = (step + 1) % STEPS.length; stopAll(); }
            if (Double.isFinite(lastVolts) && Double.isFinite(v) && Math.abs(v - lastVolts) > JUMP_VOLTS) {
                jumpSeen = true;
                msg = "JUMP in the encoder reading: its 0/1 V point is inside the travel. Re-clock the encoder.";
            }
            lastVolts = v;
            updateFeedback(v, now);
            double power;
            switch (step) {
                case 0: power = jog(); break;
                case 1: power = jog(); zeroStep(v); break;
                case 2: power = directionStep(v, now); break;
                case 3: power = jog(); scaleStep(v); break;
                case 4: power = jog(); rangeStep(v); break;
                case 5: power = closedLoop(now, true); tuneStep(); break;
                default: power = closedLoop(now, false); verifyStep();
            }
            // Battery on the turret: with a known angle, nothing pushes further out past the hard cap.
            if (feedback != null && feedback.ok() && Double.isFinite(power))
                power = org.firstinspires.ftc.teamcode.turret.TurretCap.guard(power, feedback.angleDeg(), cal.powerSign > 0);
            cr.setPower(Double.isFinite(power) ? power : 0);
            telemetry.addData("Turret cap", org.firstinspires.ftc.teamcode.turret.TurretCap.describe() + (feedback == null ? " | NO ANGLE YET: jog in small steps and watch the battery wires" : ""));
            show(v);
        }
        cr.setPower(0);
    }

    // ---------------------------------------------------------------- pages
    private double jog() {
        double x = gamepad1.right_stick_x;
        return Math.abs(x) < 0.15 ? 0 : JOG_POWER * Math.signum(x) * Math.min(1, (Math.abs(x) - 0.15) / 0.7 + 0.3);
    }

    private void zeroStep(double v) {
        if (press(2, gamepad1.y)) {
            cal.zeroVolts = v;
            msg = v > 0.3 && v < 0.7 ? String.format(Locale.US, "Zero = %.3f V. Good: well clear of the encoder's jump.", v)
                    : String.format(Locale.US, "Zero = %.3f V. TOO CLOSE to 0 or 1 V: the jump may land in the travel. Re-clock the encoder so straight is about 0.5 V.", v);
        }
    }

    private double directionStep(double v, double now) {
        if (!gamepad1.a) { pulseStart = Double.NaN; return 0; }
        if (Double.isNaN(pulseStart)) { pulseStart = now; pulseV0 = v; }
        double t = now - pulseStart;
        if (t < PULSE_SEC) return PULSE_POWER;
        if (t < PULSE_SEC + 0.3) { pulseDv = v - pulseV0; return 0; }
        if (t < 2 * PULSE_SEC + 0.3) return -PULSE_POWER;
        if (Double.isFinite(pulseDv) && Math.abs(pulseDv) > 0.004) {
            raisesWithPositive = pulseDv > 0 ? 1 : -1;
            fixPowerSign();
            msg = String.format(Locale.US, "Positive power %s the volts (%.3f V). Let go of Cross.", pulseDv > 0 ? "RAISES" : "LOWERS", pulseDv);
        } else msg = "The volts barely changed: is the pinion meshed and the servo powered? Try again.";
        return 0;
    }

    private void scaleStep(double v) {
        boolean share = gamepad1.back;
        if (Double.isNaN(cal.referenceDeg)) cal.referenceDeg = 90;
        if (share && press(3, gamepad1.dpad_up)) cal.referenceDeg = Math.min(170, cal.referenceDeg + 5);
        if (share && press(4, gamepad1.dpad_down)) cal.referenceDeg = Math.max(20, cal.referenceDeg - 5);
        if (press(5, gamepad1.a && !share)) {
            if (!Double.isFinite(cal.zeroVolts)) { msg = "Set ZERO first (page 2)."; return; }
            double dv = v - cal.zeroVolts;
            if (Math.abs(dv) < 0.02) { msg = "Hardly moved from zero: jog further LEFT to the reference angle."; return; }
            cal.degPerVolt = cal.referenceDeg / dv;
            fixPowerSign();
            double ratio = cal.impliedEncoderRatio();
            msg = String.format(Locale.US, "Scale %.0f deg/V. Encoder turns %.2f x per turret turn%s", cal.degPerVolt, ratio,
                    ratio > 1.44 ? ": TOO FAST, +/-125 deg would pass the encoder's jump. Gear the encoder slower." : " (ok).");
        }
    }

    private void rangeStep(double v) {
        if (press(6, gamepad1.x)) { cal.endVoltsA = v; ends(); }
        if (press(7, gamepad1.b)) { cal.endVoltsB = v; ends(); }
    }

    private void ends() {
        if (!Double.isFinite(cal.endVoltsA) || !Double.isFinite(cal.endVoltsB) || !Double.isFinite(cal.degPerVolt) || !Double.isFinite(cal.zeroVolts)) {
            msg = "End saved. Do ZERO and SCALE first, then both ends.";
            return;
        }
        double a = cal.angleAtVolts(cal.endVoltsA), b = cal.angleAtVolts(cal.endVoltsB);
        cal.minDeg = Math.min(a, b) + END_MARGIN_DEG;
        cal.maxDeg = Math.max(a, b) - END_MARGIN_DEG;
        boolean meets = cal.minDeg <= -125 && cal.maxDeg >= 125;
        msg = String.format(Locale.US, "Ends %.0f / %.0f deg, soft limits %.0f .. %.0f deg. +/-125 requirement: %s%s", Math.min(a, b), Math.max(a, b),
                cal.minDeg, cal.maxDeg, meets ? "MET" : "NOT MET", jumpSeen ? " | WARNING: a jump was seen, re-clock the encoder" : "");
    }

    private void tuneStep() {
        boolean share = gamepad1.back;
        if (!share && press(8, gamepad1.dpad_up)) cal.kP *= 1.15;
        if (!share && press(9, gamepad1.dpad_down)) cal.kP /= 1.15;
        if (!share && press(10, gamepad1.dpad_right)) cal.minPower = Math.min(0.3, cal.minPower + 0.01);
        if (!share && press(11, gamepad1.dpad_left)) cal.minPower = Math.max(0, cal.minPower - 0.01);
        if (share && press(12, gamepad1.dpad_up)) cal.maxPower = Math.min(1, cal.maxPower + 0.05);
        if (share && press(13, gamepad1.dpad_down)) cal.maxPower = Math.max(cal.minPower + 0.05, cal.maxPower - 0.05);
    }

    private void verifyStep() {
        if (press(14, gamepad1.y)) {
            if (!verifyPassed) msg = "NOT SAVED: hold Cross for a full passing VERIFY run first.";
            else { cal.verified = true; msg = save() ? "SAVED, VERIFIED. Restart BIOBUZZ Match to use it." : "SAVE FAILED"; }
        }
        if (press(15, gamepad1.options)) { cal.verified = false; msg = save() ? "Saved UNVERIFIED (the TeleOp will not use it)." : "SAVE FAILED"; }
    }

    // ---------------------------------------------------------------- closed loop (pages 6 and 7)
    private void updateFeedback(double v, double now) {
        if (!cal.problems().isEmpty()) { feedback = null; calText = ""; return; }
        // Only the angle map matters to the feedback; gain changes on page 6 must not reset its health.
        String t = cal.zeroVolts + "," + cal.degPerVolt + "," + cal.endVoltsA + "," + cal.endVoltsB;
        if (feedback == null || !t.equals(calText)) {
            feedback = new PositionalTurretFeedback(cal, in.getMaxVoltage());
            calText = t;
        }
        if (Double.isFinite(v)) feedback.update(v, now); else feedback.noReading(now);
    }

    private double closedLoop(double now, boolean tune) {
        if (feedback == null) { msg = "Finish pages 2-5 first: " + cal.problems().get(0); return 0; }
        if (!gamepad1.a) { seq = null; seqStart = Double.NaN; drive.reset(); feedback.commanded(Double.NaN); return 0; }
        if (seq == null) {
            seq = tune ? new double[]{0, 30, 0, 30, 0, 30, 0} : verifySequence();
            seqIndex = 0;
            seqStart = now;
            worstSettle = worstOvershoot = peak = 0;
            seqFailed = false;
            verifyPassed = false;
        }
        if (!feedback.ok()) {
            msg = "Feedback " + feedback.health() + ": stopped";
            if (seqIndex > 0) seqFailed = true;
            seqStart = now;
            return 0;
        }
        double target = seq[Math.min(seqIndex, seq.length - 1)];
        double measured = feedback.angleDeg(), vel = feedback.velocityDegPerSec();
        feedback.commanded(target);
        CrTurretDrive.Output o = drive.update(cal, target, measured, vel, true, now);
        if (o.fault) { msg = "STOPPED: " + o.status; seqFailed = true; return 0; }
        double start = seqIndex == 0 ? 0 : seq[seqIndex - 1];
        if (Double.isFinite(measured)) peak = Math.max(peak, (measured - target) * Math.signum(target - start));
        double t = now - seqStart;
        if (seqIndex < seq.length && (o.onTarget || t > STEP_SETTLE_SEC)) {
            if (!o.onTarget) seqFailed = true;
            worstSettle = Math.max(worstSettle, t);
            worstOvershoot = Math.max(worstOvershoot, peak);
            seqIndex++;
            seqStart = now;
            peak = 0;
            if (seqIndex >= seq.length) {
                verifyPassed = !tune && !seqFailed && worstOvershoot < 8;
                msg = String.format(Locale.US, "%s: slowest %.2f s, worst overshoot %.1f deg%s", tune ? "Step test done" : seqFailed ? "VERIFY FAILED" : "VERIFY PASSED",
                        worstSettle, worstOvershoot, tune ? "" : verifyPassed ? ". Triangle saves." : ". Tune on page 6 and try again.");
            }
        }
        return seqIndex >= seq.length ? 0 : o.power;
    }

    private double[] verifySequence() {
        boolean far = cal.minDeg <= -120 && cal.maxDeg >= 120;
        return far ? new double[]{0, 60, 0, -60, 0, 120, 0, -120, 0} : new double[]{0, 60, 0, -60, 0};
    }

    // ---------------------------------------------------------------- helpers
    private void fixPowerSign() {
        if (raisesWithPositive != 0 && Double.isFinite(cal.degPerVolt)) cal.powerSign = raisesWithPositive * (cal.degPerVolt > 0 ? 1 : -1);
    }

    private void stopAll() { cr.setPower(0); seq = null; pulseStart = Double.NaN; drive.reset(); if (feedback != null) feedback.commanded(Double.NaN); }

    private boolean save() { return BringUpStorage.write(MatchTurret.ENCODER_FILE, cal.toText()); }

    private void show(double v) {
        telemetry.addData("Page (L1/R1)", STEPS[step]);
        telemetry.addData("Encoder", "%.3f V%s", v, jumpSeen ? "  (JUMP SEEN)" : "");
        if (feedback != null) telemetry.addData("Measured", feedback.describe());
        else if (Double.isFinite(cal.zeroVolts) && Double.isFinite(cal.degPerVolt)) telemetry.addData("Angle (uncalibrated)", "%.1f deg", cal.angleAtVolts(v));
        telemetry.addData("Zero / scale", "%s V / %s deg/V", f(cal.zeroVolts), f(cal.degPerVolt));
        telemetry.addData("Power sign (+ = left)", cal.powerSign == 0 ? "not measured" : String.valueOf(cal.powerSign));
        telemetry.addData("Ends A / B", "%s / %s V, soft limits %s .. %s deg", f(cal.endVoltsA), f(cal.endVoltsB), f(cal.minDeg), f(cal.maxDeg));
        telemetry.addData("kP / friction / max", "%.4f / %.2f / %.2f", cal.kP, cal.minPower, cal.maxPower);
        telemetry.addData("Reference angle (Share + D-pad, page 4)", "%s deg LEFT", f(cal.referenceDeg));
        telemetry.addData("Status", cal.problems().isEmpty() ? (cal.verified ? "VERIFIED" : "ready to VERIFY") : cal.problems().get(0));
        switch (step) {
            case 0: telemetry.addLine("Hold right stick to jog. Volts stuck near 0? Move \"" + MatchTurret.ENCODER_NAME + "\" to the other channel number."); break;
            case 1: telemetry.addLine("Turret STRAIGHT, then Triangle."); break;
            case 2: telemetry.addLine("HOLD Cross: short pulse each way."); break;
            case 3: telemetry.addLine("Jog to the reference angle LEFT of straight (protractor), then Cross."); break;
            case 4: telemetry.addLine("Jog SLOWLY into each end: Square = end A, Circle = end B."); break;
            case 5: telemetry.addLine("HOLD Cross: 0/+30 steps. D-pad up/down kP, L/R friction, Share+up/down max power."); break;
            default: telemetry.addLine("HOLD Cross: verify run. Triangle = save VERIFIED, Options = save unverified.");
        }
        if (!msg.isEmpty()) telemetry.addLine(">> " + msg);
        telemetry.update();
    }

    private static String f(double v) { return Double.isFinite(v) ? String.format(Locale.US, "%.3f", v) : "-"; }

    private boolean press(int i, boolean now) { boolean p = now && !was[i]; was[i] = now; return p; }
}
