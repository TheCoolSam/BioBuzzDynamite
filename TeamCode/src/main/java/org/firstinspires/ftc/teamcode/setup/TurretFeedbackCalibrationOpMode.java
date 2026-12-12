package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.turret.PositionalTurretFeedback;
import org.firstinspires.ftc.teamcode.turret.TurretFeedbackCalibration;
import org.firstinspires.ftc.teamcode.turret.TurretHardwareConfig;

import java.util.List;
import java.util.Locale;

/**
 * Turret Feedback Calibration: Axon MAX MK2 (Servo Mode) pinion + 4th-wire analog feedback.
 *
 * <p>Wiring: servo's 3-pin lead in its servo port as before; the 4th (feedback) wire to an analog port, added to the
 * configuration as an "Analog Input" named {@value MatchTurret#FEEDBACK_NAME}. Feedback signal ground is shared
 * through the servo port. Robot on blocks, turret free, cables free.
 *
 * <p>Steps (gamepad 1, L1/R1 change step):
 * <ol>
 *   <li>LIVE: raw volts, angle, velocity, health.</li>
 *   <li>RANGE: D-pad left/right jog the servo (D-pad up/down = fine). Find the furthest SAFE point each way (no
 *       cable pull, no hard stop) and press Square (one end) and Circle (other end).</li>
 *   <li>SWEEP: Cross steps the servo through that range, waits for the voltage to settle at each step, and records
 *       the table. A reversing or wrapping voltage is refused.</li>
 *   <li>ZERO: jog until the turret points straight forward (line it up with the frame), press Triangle.</li>
 *   <li>SCALE: set the reference angle with D-pad up/down (marks you have drawn, e.g. 90 deg LEFT), jog the turret to
 *       that mark, press Cross. This MEASURES turret degrees per servo command (servo range and gear ratio together).</li>
 *   <li>VERIFY: Cross runs 0, +20 (LEFT), 0, -20 (RIGHT), 0 and measures repeatability. Watch the direction. If
 *       correct, press Triangle to save as VERIFIED (competition closed loop needs this).</li>
 * </ol>
 * Nothing is saved until VERIFY's Triangle (or Options to save unverified).
 */
// Hidden from the Driver Hub list (Dec 2026, easier tuning): Axon 4th wire does not work on this robot; Setup 4b is the turret setup. Delete this line to show it again.
@com.qualcomm.robotcore.eventloop.opmode.Disabled
@TeleOp(name = "Setup 4: Turret Feedback Calibration", group = "Setup")
public final class TurretFeedbackCalibrationOpMode extends LinearOpMode {
    private static final String[] STEPS = {"1 LIVE", "2 RANGE", "3 SWEEP", "4 ZERO", "5 SCALE", "6 VERIFY"};
    private static final int SWEEP_POINTS = 11;

    private Servo servo;
    private AnalogInput in;
    private TurretFeedbackCalibration cal;
    private double cmd = 0.5, endA = Double.NaN, endB = Double.NaN, referenceDeg = 90;
    private int step;
    private String msg = "";
    private final boolean[] was = new boolean[16];

    @Override
    public void runOpMode() {
        org.firstinspires.ftc.teamcode.robot.BulkReads.auto(hardwareMap);   // one bulk read per hub, refreshed automatically
        try { servo = hardwareMap.get(Servo.class, TurretHardwareConfig.SERVO_NAME); } catch (RuntimeException e) { servo = null; }
        try { in = hardwareMap.get(AnalogInput.class, MatchTurret.FEEDBACK_NAME); } catch (RuntimeException e) { in = null; }
        cal = TurretFeedbackCalibration.fromText(BringUpStorage.read(MatchTurret.FEEDBACK_FILE));
        if (cal.revision != TurretFeedbackCalibration.REVISION) cal = new TurretFeedbackCalibration();
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmRange(MatchTurret.AXON);
        telemetry.addLine("Robot on blocks. Turret free to turn, cables free. START, then L1/R1 change step.");
        telemetry.addData("Servo \"" + TurretHardwareConfig.SERVO_NAME + "\"", servo == null ? "MISSING (must be a Servo, not CR)" : "ok");
        telemetry.addData("Analog \"" + MatchTurret.FEEDBACK_NAME + "\"", in == null ? "MISSING: add an Analog Input to the config" : String.format(Locale.US, "%.3f V (max %.2f V)", in.getVoltage(), in.getMaxVoltage()));
        telemetry.update();
        waitForStart();
        if (servo == null || in == null) { while (opModeIsActive()) { telemetry.addLine("Servo or analog input missing: see INIT screen."); telemetry.update(); idle(); } return; }
        servo.setPosition(cmd);
        PositionalTurretFeedback live = null;
        double lastCalText = Double.NaN;
        while (opModeIsActive()) {
            if (press(0, gamepad1.left_bumper)) step = (step + STEPS.length - 1) % STEPS.length;
            if (press(1, gamepad1.right_bumper)) step = (step + 1) % STEPS.length;
            if (cal.usable() && (live == null || lastCalText != cal.toText().hashCode())) {
                live = new PositionalTurretFeedback(cal, in.getMaxVoltage());
                lastCalText = cal.toText().hashCode();
            }
            double v = in.getVoltage(), now = getRuntime();
            if (live != null) { live.commanded(cal.angleAtCommand(cmd)); live.update(v, now); }
            telemetry.addLine("=== " + STEPS[step] + " ===  (L1/R1: step)");
            telemetry.addData("Feedback", "%.3f V | servo command %.3f", v, cmd);
            telemetry.addData("Measured", live == null ? "no usable calibration yet" : live.describe());
            switch (step) {
                case 1: rangeStep(); break;
                case 2: sweepStep(); break;
                case 3: zeroStep(); break;
                case 4: scaleStep(); break;
                case 5: verifyStep(); break;
                default: liveStep();
            }
            if (press(2, gamepad1.options)) msg = save(false);
            List<String> problems = cal.problems();
            telemetry.addData("Calibration", problems.isEmpty() ? (cal.verified ? "USABLE, VERIFIED" : "USABLE, not verified") : problems.get(0));
            if (!msg.isEmpty()) telemetry.addLine(">> " + msg);
            telemetry.update();
        }
        servo.setPosition(Double.isFinite(cal.zeroCommand) ? cal.zeroCommand : 0.5);
    }

    private void liveStep() {
        telemetry.addLine("Turn nothing. Shows the live reading. D-pad jogs (small) so you can watch the angle follow.");
        jog();
        if (cal.usable()) {
            telemetry.addData("Gear ratio check", "%.2f servo turns per turret turn (from the nominal 350 deg servo range; design 2.5)", cal.impliedGearRatio());
            telemetry.addData("Reachable turret travel", "%.0f deg total; soft limits %.0f..%.0f", cal.reachableTravelDeg(), cal.minDeg, cal.maxDeg);
        }
    }

    private void rangeStep() {
        telemetry.addLine("Jog with the D-pad to the furthest SAFE point each way. Square = this end, Circle = other end.");
        jog();
        if (press(3, gamepad1.x)) { endA = cmd; msg = String.format(Locale.US, "End A = %.3f", cmd); }
        if (press(4, gamepad1.b)) { endB = cmd; msg = String.format(Locale.US, "End B = %.3f", cmd); }
        telemetry.addData("Ends", "%s / %s", f(endA), f(endB));
    }

    private void sweepStep() {
        telemetry.addLine("Cross: step through the range and record the table (hands clear).");
        if (!(Double.isFinite(endA) && Double.isFinite(endB) && Math.abs(endA - endB) > 0.05)) { telemetry.addLine("Set both ends in step 2 first."); return; }
        if (!press(5, gamepad1.a)) return;
        double lo = Math.min(endA, endB), hi = Math.max(endA, endB);
        cal.points.clear();
        cal.verified = false;
        for (int i = 0; i < SWEEP_POINTS && opModeIsActive(); i++) {
            cmd = lo + (hi - lo) * i / (SWEEP_POINTS - 1);
            servo.setPosition(cmd);
            double v = settle();
            if (!Double.isFinite(v)) { msg = "Voltage never settled at " + f(cmd) + ": jammed or wire loose. Sweep stopped."; return; }
            cal.addPoint(cmd, v);
            telemetry.addData("Sweep", "%d/%d: %.3f -> %.3f V", i + 1, SWEEP_POINTS, cmd, v);
            telemetry.update();
        }
        // Repeatability: come back to the middle from the other side.
        double mid = cal.points.get(SWEEP_POINTS / 2)[0], first = cal.points.get(SWEEP_POINTS / 2)[1];
        cmd = mid;
        servo.setPosition(cmd);
        double again = settle();
        cal.repeatVolts = Math.abs(again - first);
        List<String> p = cal.problems();
        boolean tableOk = true;
        for (String s : p) if (s.contains("wraps") || s.contains("did not change") || s.contains("fewer")) { tableOk = false; msg = "SWEEP REFUSED: " + s; }
        if (tableOk) msg = String.format(Locale.US, "Table recorded, %.3f..%.3f V. Returning to the middle differed by %.3f V.", cal.minVolts(), cal.maxVolts(), cal.repeatVolts);
    }

    private void zeroStep() {
        telemetry.addLine("Jog until the turret points STRAIGHT FORWARD, then Triangle.");
        jog();
        if (press(6, gamepad1.y)) { cal.zeroCommand = cmd; cal.verified = false; limits(); msg = String.format(Locale.US, "Zero = %.3f", cmd); }
        telemetry.addData("Zero", f(cal.zeroCommand));
    }

    private void scaleStep() {
        if (press(7, gamepad1.dpad_up && gamepad1.back)) referenceDeg = Math.min(180, referenceDeg + 15);
        if (press(8, gamepad1.dpad_down && gamepad1.back)) referenceDeg = Math.max(-180, referenceDeg - 15);
        telemetry.addData("Reference mark", "%.0f deg %s  (Share + D-pad up/down changes it)", Math.abs(referenceDeg), referenceDeg >= 0 ? "LEFT" : "RIGHT");
        telemetry.addLine("Jog the turret onto that mark (measured with a protractor or drawn marks), then Cross.");
        if (!gamepad1.back) jog();
        if (press(9, gamepad1.a)) {
            if (!Double.isFinite(cal.zeroCommand)) { msg = "Set ZERO first"; return; }
            double d = cmd - cal.zeroCommand;
            if (Math.abs(d) < 0.02) { msg = "Too close to zero: pick a mark further away"; return; }
            cal.turretDegPerCommand = referenceDeg / d;
            cal.referenceDeg = referenceDeg;
            cal.verified = false;
            limits();
            msg = String.format(Locale.US, "%.1f turret deg per command unit -> %.2f servo turns per turret turn (design 2.5)%s",
                    cal.turretDegPerCommand, cal.impliedGearRatio(), Math.abs(cal.impliedGearRatio() - 2.5) > 0.25 ? "  ** DOES NOT MATCH 2.5: check gears / servo range **" : "");
        }
    }

    private void verifyStep() {
        telemetry.addLine("Cross: 0, +20 (LEFT), 0, -20 (RIGHT), 0. Watch: +20 must turn LEFT. Then Triangle = save VERIFIED.");
        if (!cal.usable()) { telemetry.addLine("Not usable yet: " + cal.problems().get(0)); return; }
        if (press(10, gamepad1.a)) {
            double[] seq = {0, 20, 0, -20, 0};
            double[] zeroV = new double[3];
            int k = 0;
            for (double a : seq) {
                if (!opModeIsActive()) return;
                cmd = cal.commandAtAngle(a);
                servo.setPosition(cmd);
                double v = settle();
                double c = cal.commandAtVolts(v);
                telemetry.addData("At " + a, "%.3f V -> %.1f deg", v, Double.isFinite(c) ? cal.angleAtCommand(c) : Double.NaN);
                telemetry.update();
                if (a == 0 && k < 3) zeroV[k++] = v;
            }
            double spread = Math.max(Math.abs(zeroV[0] - zeroV[1]), Math.max(Math.abs(zeroV[1] - zeroV[2]), Math.abs(zeroV[0] - zeroV[2])));
            cal.repeatVolts = spread;
            double degPerVolt = Math.abs(cal.turretDegPerCommand * (cal.points.get(cal.points.size() - 1)[0] - cal.points.get(0)[0]) / (cal.maxVolts() - cal.minVolts()));
            msg = String.format(Locale.US, "Repeatability at 0: %.3f V = about %.1f turret deg. Did +20 go LEFT?", spread, spread * degPerVolt);
        }
        if (press(11, gamepad1.y)) msg = save(true);
    }

    private String save(boolean verified) {
        if (!cal.usable()) return "NOT SAVED: " + cal.problems().get(0);
        cal.verified = verified;
        return BringUpStorage.write(MatchTurret.FEEDBACK_FILE, cal.toText()) ? (verified ? "SAVED, VERIFIED. Restart OpModes to use it." : "SAVED (not verified: competition stays straight)") : "SAVE FAILED: " + BringUpStorage.lastError();
    }

    /** Soft limits: the calibrated range minus 3 degrees each side. */
    private void limits() {
        if (!Double.isFinite(cal.zeroCommand) || !Double.isFinite(cal.turretDegPerCommand) || cal.points.size() < 2) return;
        double a = cal.angleAtCommand(cal.points.get(0)[0]), b = cal.angleAtCommand(cal.points.get(cal.points.size() - 1)[0]);
        cal.minDeg = Math.min(a, b) + 3;
        cal.maxDeg = Math.max(a, b) - 3;
    }

    /** Small jog with the D-pad, inside 0..1. */
    private void jog() {
        double d = gamepad1.dpad_left ? -0.004 : gamepad1.dpad_right ? 0.004 : gamepad1.dpad_down ? -0.001 : gamepad1.dpad_up ? 0.001 : 0;
        if (d != 0) { cmd = Math.max(0, Math.min(1, cmd + d)); servo.setPosition(cmd); }
    }

    /** Waits until the voltage stops changing (within 5 mV over 150 ms), at most 2 s. NaN if it never settles. */
    private double settle() {
        double start = getRuntime(), last = in.getVoltage(), stableSince = getRuntime();
        while (opModeIsActive() && getRuntime() - start < 2.0) {
            sleep(20);
            double v = in.getVoltage();
            if (Math.abs(v - last) > 0.005) { stableSince = getRuntime(); last = v; }
            if (getRuntime() - stableSince > 0.15 && getRuntime() - start > 0.3) return v;
        }
        return Double.NaN;
    }

    private boolean press(int i, boolean now) { boolean p = now && !was[i]; was[i] = now; return p; }

    private static String f(double v) { return Double.isFinite(v) ? String.format(Locale.US, "%.3f", v) : "-"; }
}
