package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

/**
 * Mechanism Test: intake and transfer tuned separately, motor current, and ball-path timing. Gamepad 1.
 * Flywheel stays off (this tests the path up to the ball sensor).
 *
 * <ul>
 *   <li>Hold R2: intake at its power. Hold R1: transfer at its power. Hold L2: both reverse.</li>
 *   <li>D-pad up/down: intake power. D-pad right/left: transfer power (0.05 steps).</li>
 *   <li>Cross: ball-path run: both forward until the ball sensor sees a ball (max 4 s); shows the time. Do it with
 *       pollen and with nectar, several times each.</li>
 *   <li>STALL: hold R1 with the transfer deliberately blocked by a ball for a second, then press Triangle: 80% of the
 *       peak current becomes the jam threshold. Square clears it (current jam check off).</li>
 *   <li>Options saves powers and threshold for the TeleOp.</li>
 * </ul>
 * Motor and gear changes (e.g. 1150 rpm intake, 435 rpm transfer) are mechanical: after one, run this again
 * and re-tune the powers here; the code needs no change because it drives by power, not by rpm.
 */
@TeleOp(name = "Setup 7: Intake + Transfer Test", group = "Setup")
public final class MechanismTestOpMode extends LinearOpMode {
    private final boolean[] was = new boolean[10];

    @Override
    public void runOpMode() {
        MatchSettings settings = MatchSettings.load();
        DcMotor intake = motor("intake", DriveDirections.intakeReversed()), transfer = motor("transfer", DriveDirections.transferReversed());
        BallColorSensor color;
        try { color = new BallColorSensor(BringUpStorage.colors()); color.initialize(hardwareMap); } catch (RuntimeException e) { color = null; }
        telemetry.addData("intake / transfer / ball sensor", "%s / %s / %s", intake == null ? "MISSING" : "ok", transfer == null ? "MISSING" : "ok",
                color == null ? "MISSING" : color.taught() ? "taught" : "NOT TAUGHT (Setup 2)");
        telemetry.update();
        waitForStart();
        double peak = 0, runStart = Double.NaN, lastTime = Double.NaN;
        String msg = "";
        while (opModeIsActive()) {
            double now = getRuntime();
            if (press(0, gamepad1.dpad_up)) settings.intakePower = Math.min(1, settings.intakePower + 0.05);
            if (press(1, gamepad1.dpad_down)) settings.intakePower = Math.max(0.1, settings.intakePower - 0.05);
            if (press(2, gamepad1.dpad_right)) settings.transferPower = Math.min(1, settings.transferPower + 0.05);
            if (press(3, gamepad1.dpad_left)) settings.transferPower = Math.max(0.1, settings.transferPower - 0.05);
            boolean ball = false;
            if (color != null && color.taught()) { try { color.read(); ball = color.present(); } catch (RuntimeException ignored) { } }
            if (press(4, gamepad1.a)) { runStart = now; msg = "Ball-path run..."; }
            boolean run = Double.isFinite(runStart);
            if (run && (ball || now - runStart > 4)) {
                lastTime = now - runStart;
                msg = ball ? String.format(Locale.US, "Ball reached the sensor in %.2f s", lastTime) : "NO BALL at the sensor after 4 s: stuck or not fed";
                runStart = Double.NaN;
                run = false;
            }
            boolean rev = gamepad1.left_trigger > 0.3;
            double ip = rev ? -1 : gamepad1.right_trigger > 0.3 || run ? settings.intakePower : 0;
            double tp = rev ? -1 : gamepad1.right_bumper || run ? settings.transferPower : 0;
            if (intake != null) intake.setPower(ip);
            if (transfer != null) transfer.setPower(tp);
            double ia = amps(intake), ta = amps(transfer);
            if (tp > 0 && Double.isFinite(ta)) peak = Math.max(peak, ta); else if (tp == 0) peak = 0;
            if (press(5, gamepad1.y)) {
                if (peak < 0.5) msg = "No load seen: hold R1 with the transfer blocked first";
                else { settings.transferStallAmps = 0.8 * peak; msg = String.format(Locale.US, "Jam threshold %.1f A (80%% of %.1f A peak)", settings.transferStallAmps, peak); }
            }
            if (press(6, gamepad1.x)) { settings.transferStallAmps = Double.NaN; msg = "Jam threshold cleared (current check off)"; }
            if (press(7, gamepad1.options)) msg = settings.save() ? "SAVED" : "SAVE FAILED";
            telemetry.addData("Intake power (D-pad up/down)", "%.2f | %s", settings.intakePower, a(ia));
            telemetry.addData("Transfer power (D-pad L/R)", "%.2f | %s | peak %.1f A", settings.transferPower, a(ta), peak);
            telemetry.addData("Ball at sensor", ball);
            telemetry.addData("Last ball-path time", Double.isFinite(lastTime) ? String.format(Locale.US, "%.2f s", lastTime) : "-");
            telemetry.addData("Jam threshold", Double.isFinite(settings.transferStallAmps) ? String.format(Locale.US, "%.1f A", settings.transferStallAmps) : "not set");
            telemetry.addLine("R2 intake | R1 transfer | L2 reverse | Cross ball-path run | Triangle set jam threshold | Options save");
            if (!msg.isEmpty()) telemetry.addLine(">> " + msg);
            telemetry.update();
        }
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
    }

    private DcMotor motor(String name, boolean reversed) {
        try {
            DcMotor m = hardwareMap.get(DcMotor.class, name);
            m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            return m;
        } catch (RuntimeException e) { return null; }
    }

    private static double amps(DcMotor m) {
        if (!(m instanceof DcMotorEx)) return Double.NaN;
        try { return ((DcMotorEx) m).getCurrent(CurrentUnit.AMPS); } catch (RuntimeException e) { return Double.NaN; }
    }

    private static String a(double amps) { return Double.isFinite(amps) ? String.format(Locale.US, "%.1f A", amps) : "no current reading"; }

    private boolean press(int i, boolean now) { boolean p = now && !was[i]; was[i] = now; return p; }
}
