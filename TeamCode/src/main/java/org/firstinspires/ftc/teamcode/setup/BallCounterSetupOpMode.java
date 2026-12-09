package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.scoring.BallRetention;
import org.firstinspires.ftc.teamcode.scoring.IntakeDipCounter;
import org.firstinspires.ftc.teamcode.scoring.IntakeDipTuner;

import java.util.Locale;

/**
 * Setup 7b: automatic ball counting from the intake (or transfer) speed dip, and the slow inward hold. Run Setup 7
 * first. Needs the motor's ENCODER CABLE plugged into the hub next to its power port. Flywheel stays off. Gamepad 1.
 *
 * <ol>
 *   <li>D-pad left/right: count on the INTAKE (recommended) or the TRANSFER motor.</li>
 *   <li>Hold R1: run intake + transfer inward at their Setup 7 power (the transfer stops when the colour sensor sees
 *       a ball, as in a match). L2: both backwards.</li>
 *   <li>Square: EMPTY run. Hold R1 with no balls for 2+ seconds: this records the motor's own wobble.</li>
 *   <li>Cross: BALL run. Hold R1 and feed balls ONE AT A TIME, about a second apart (at least 3). D-pad up/down: how
 *       many balls you fed. An intake with two shafts makes two dips per ball, so the dip count can be double.
 *       Empty the robot (L2) between runs.</li>
 *   <li>Triangle: suggestion. It works out the dips per ball and the time between a ball's two dips, sets the counter
 *       to count each ball once, then plays your runs back: it only says OK if the empty run counts 0 and the ball
 *       run counts exactly the balls you fed.</li>
 *   <li>Options: save. The counter is only switched ON when the suggestion passed. Create + Options: save with the
 *       counter OFF.</li>
 *   <li>Create + Cross: slow hold on/off. Create + D-pad up/down: hold power (5..30 %). Hold L1: try the hold power on
 *       the intake alone (check it holds balls but does not suck a floor ball in hard).</li>
 * </ol>
 */
@TeleOp(name = "Setup 7b: Ball Counter", group = "Setup")
public final class BallCounterSetupOpMode extends LinearOpMode {
    private final boolean[] was = new boolean[16];

    @Override
    public void runOpMode() {
        MechanismProfiles mech = MechanismProfiles.load(MatchSettings.load());
        String saved = BringUpStorage.read(IntakeDipCounter.FILE);
        IntakeDipCounter.Config cfg = IntakeDipCounter.Config.fromText(saved);
        BallRetention.Config hold = BallRetention.Config.fromText(saved);
        DcMotor intake = motor(mech.intake.deviceName), transfer = motor(mech.transfer.deviceName);
        BallColorSensor color;
        try { color = new BallColorSensor(BringUpStorage.colors()); color.initialize(hardwareMap); } catch (RuntimeException e) { color = null; }
        IntakeDipTuner tuner = new IntakeDipTuner();
        IntakeDipCounter live = new IntakeDipCounter(cfg.copy());
        IntakeDipTuner.Suggestion sug = null;
        int fed = 3;
        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("Intake \"" + mech.intake.deviceName + "\"", intake == null ? "MISSING" : "ok");
            telemetry.addData("Transfer \"" + mech.transfer.deviceName + "\"", transfer == null ? "MISSING" : "ok");
            telemetry.addData("Saved counter", cfg.enabled && cfg.tuned ? String.format(Locale.US, "ON, %s, %.0f %% dip", cfg.motor, cfg.dipFraction * 100) : "OFF");
            telemetry.addData("Saved hold", hold.enabled ? String.format(Locale.US, "ON at %.0f %%", hold.holdPower * 100) : "OFF");
            telemetry.addLine("Plug the counted motor's encoder cable in first.");
            telemetry.update();
        }
        String msg = "Square = empty run, Cross = ball run";
        while (opModeIsActive()) {
            double now = getRuntime();
            boolean create = gamepad1.back;
            if (press(0, gamepad1.dpad_right && !create) || press(1, gamepad1.dpad_left && !create)) {
                cfg.motor = cfg.motor == IntakeDipCounter.Motor.INTAKE ? IntakeDipCounter.Motor.TRANSFER : IntakeDipCounter.Motor.INTAKE;
                tuner = new IntakeDipTuner(); live = new IntakeDipCounter(cfg.copy()); sug = null;
                msg = "Counting on the " + cfg.motor + ": run empty (Square) and balls (Cross) again";
            }
            if (press(2, gamepad1.x && !create)) { tuner.start(IntakeDipTuner.Phase.EMPTY); msg = "EMPTY run: hold R1 with no balls for 2+ s"; }
            if (press(3, gamepad1.a && !create)) { tuner.start(IntakeDipTuner.Phase.BALLS); msg = "BALL run: hold R1, feed balls one at a time"; }
            if (press(10, gamepad1.dpad_up && !create)) fed = Math.min(12, fed + 1);
            if (press(11, gamepad1.dpad_down && !create)) fed = Math.max(1, fed - 1);
            if (press(4, gamepad1.y && !create)) { sug = tuner.suggest(cfg, fed); msg = (sug.ok ? "OK: " : "NOT YET: ") + sug.why; }
            if (press(5, gamepad1.a && create)) { hold.enabled = !hold.enabled; msg = "Slow hold " + (hold.enabled ? "ON" : "OFF") + " (Options to save)"; }
            if (press(6, gamepad1.dpad_up && create)) hold.holdPower = Math.min(0.3, Math.round((hold.holdPower + 0.05) * 20) / 20.0);
            if (press(7, gamepad1.dpad_down && create)) hold.holdPower = Math.max(0.05, Math.round((hold.holdPower - 0.05) * 20) / 20.0);
            if (press(8, gamepad1.options && !create)) {
                if (sug != null && sug.ok) { cfg = sug.config.copy(); live = new IntakeDipCounter(cfg.copy()); }
                msg = save(cfg, hold) ? (cfg.enabled && cfg.tuned ? "SAVED: counter ON" : "SAVED: counter OFF (no passing suggestion)") : "SAVE FAILED: " + BringUpStorage.lastError();
            }
            if (press(9, gamepad1.options && create)) {
                cfg.enabled = false;
                msg = save(cfg, hold) ? "SAVED: counter OFF" : "SAVE FAILED: " + BringUpStorage.lastError();
            }

            boolean ball = false;
            if (color != null && color.taught()) { try { color.read(); ball = color.present(); } catch (RuntimeException ignored) { } }
            boolean run = gamepad1.right_bumper, back = gamepad1.left_trigger > 0.3, tryHold = gamepad1.left_bumper && !run && !back;
            double in = back ? -1 : run ? 1 : 0, tr = back ? -1 : run && !ball ? 1 : 0;
            set(intake, mech.intake.output(tryHold ? hold.holdPower : in, 0.02));
            set(transfer, mech.transfer.output(tr, 0.02));
            boolean onTransfer = cfg.motor == IntakeDipCounter.Motor.TRANSFER;
            DcMotor counted = onTransfer ? transfer : intake;
            double cmd = onTransfer ? tr : in;
            double speed = counted instanceof DcMotorEx ? ((DcMotorEx) counted).getVelocity() : Double.NaN;
            tuner.update(now, cmd, speed);
            live.update(now, cmd, speed, back);

            telemetry.addLine(msg);
            telemetry.addData("Counting on", "%s (D-pad L/R)", cfg.motor);
            telemetry.addData("Speed", "%.0f ticks/s%s", Math.abs(speed), run && Math.abs(speed) < 1 ? "  <<< 0 while running: encoder cable?" : "");
            telemetry.addData("Tuning", "%s: %s", tuner.phase(), tuner.describe());
            telemetry.addData("Balls fed", "%d (D-pad up/down)", fed);
            if (sug != null) {
                telemetry.addData("Dips per ball", Double.isFinite(sug.dipsPerBall) ? String.format(Locale.US, "%.1f", sug.dipsPerBall) : "-");
                telemetry.addData("Gap", "%s inside a ball, %s between balls",
                        Double.isFinite(sug.shaftGapSec) ? String.format(Locale.US, "%.2f s", sug.shaftGapSec) : "-",
                        Double.isFinite(sug.ballGapSec) ? String.format(Locale.US, "%.2f s", sug.ballGapSec) : "-");
                if (sug.replayBalls >= 0) telemetry.addData("Played back", "%d of %d balls, %d on the empty run", sug.replayBalls, fed, sug.replayEmpty);
            }
            if (cfg.tuned) telemetry.addData("Saved settings", live.describe());
            telemetry.addData("Slow hold", "%s at %.0f %% (Create+Cross, Create+D-pad, try with L1)", hold.enabled ? "ON" : "OFF", hold.holdPower * 100);
            telemetry.addLine("R1 run | L2 back | Square empty | Cross balls | D-pad balls fed | Triangle suggest | Options save | Create+Options save OFF");
            telemetry.update();
        }
        set(intake, 0); set(transfer, 0);
    }

    private static boolean save(IntakeDipCounter.Config cfg, BallRetention.Config hold) {
        return BringUpStorage.write(IntakeDipCounter.FILE, cfg.toText() + hold.toText());
    }

    private DcMotor motor(String name) {
        try {
            DcMotor m = hardwareMap.get(DcMotor.class, name);
            m.setDirection(DcMotorSimple.Direction.FORWARD);   // the profile applies the direction
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setPower(0);
            return m;
        } catch (RuntimeException e) { return null; }
    }

    private static void set(DcMotor m, double p) { if (m != null) m.setPower(p); }

    private boolean press(int i, boolean now) { boolean p = now && !was[i]; was[i] = now; return p; }
}
