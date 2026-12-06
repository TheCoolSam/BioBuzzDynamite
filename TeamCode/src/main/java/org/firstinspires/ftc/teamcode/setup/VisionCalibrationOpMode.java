package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.match.AllianceColor;
import org.firstinspires.ftc.teamcode.vision.hive.HiveTargetSelector;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Vision Calibration: Limelight sign, yaw offset, pitch and lens position, plus lock stability.
 * Robot on the field (or with HIVE tags in view), gamepad 1. The turret is held where it is.
 *
 * <ul>
 *   <li>Square / Circle: alliance BLUE / RED (only that alliance's CELLs count).</li>
 *   <li>SIGN (automatic): with a CELL locked, robot still, press Cross; turn the ROBOT about 20 deg LEFT by hand; press
 *       Cross again. The target must move RIGHT (error goes down by about the turn). If it went the other way the
 *       camera sign is flipped and saved.</li>
 *   <li>YAW OFFSET: turret at its zero, robot lined up so the CELL is exactly straight ahead of the turret axis (tape
 *       line), press Triangle: the remaining error becomes the offset.</li>
 *   <li>PITCH: measure the camera's upward tilt with a level app; Share + D-pad up/down (1 deg). Needed for up/down
 *       CELL detection and the field model; NaN until set.</li>
 *   <li>LENS: measure the lens distance in front of the turret axis; Share + D-pad left/right (0.5 in).</li>
 *   <li>Options saves.</li>
 * </ul>
 */
@TeleOp(name = "Setup 6: Vision Calibration", group = "Setup")
public final class VisionCalibrationOpMode extends LinearOpMode {
    private final boolean[] was = new boolean[12];

    @Override
    public void runOpMode() {
        MatchSettings settings = MatchSettings.load();
        List<String> missing = new ArrayList<String>();
        MatchTurret turret = new MatchTurret(hardwareMap, settings, missing);
        MatchOdometry odometry = new MatchOdometry(hardwareMap, settings, missing, false);
        AllianceColor alliance = AllianceColor.RED;
        telemetry.addData("Missing", missing.isEmpty() ? "nothing" : missing);
        telemetry.addLine("The turret stays where it is. START.");
        telemetry.update();
        waitForStart();
        String msg = "";
        double signHeading = Double.NaN, signError = Double.NaN;
        int lockChanges = 0;
        boolean offsetSet = false;
        HiveTargetSelector.State lastState = null;
        double sum = 0, sumSq = 0;
        int n = 0;
        while (opModeIsActive()) {
            double now = getRuntime();
            odometry.update(now);
            turret.readFeedback(now);
            if (gamepad1.x) alliance = AllianceColor.BLUE;
            if (gamepad1.b) alliance = AllianceColor.RED;
            turret.look(alliance);
            HiveTargetSelector.Result t = turret.target();
            if (t.state != lastState) { lockChanges++; lastState = t.state; }
            if (t.state == HiveTargetSelector.State.LOCKED && Double.isFinite(t.errorDeg)) {
                sum += t.errorDeg; sumSq += t.errorDeg * t.errorDeg; n++;
                if (n > 200) { sum = sumSq = 0; n = 0; }
            }
            boolean share = gamepad1.back;
            if (press(0, gamepad1.a && !share)) {
                if (!(t.state == HiveTargetSelector.State.LOCKED && Double.isFinite(t.errorDeg) && Double.isFinite(odometry.headingDeg()))) msg = "Need a LOCKED CELL and the Pinpoint heading";
                else if (Double.isNaN(signHeading)) { signHeading = odometry.headingDeg(); signError = t.errorDeg; msg = "Now turn the ROBOT about 20 deg LEFT by hand, then Cross"; }
                else {
                    double dh = odometry.headingDeg() - signHeading, de = t.errorDeg - signError;
                    if (Math.abs(dh) < 8) msg = "Turned only " + Math.round(dh) + " deg: turn more, then Cross";
                    else {
                        double ratio = de / dh;   // must be about -1
                        if (ratio < -0.5 && ratio > -1.5) msg = String.format(Locale.US, "Camera sign CORRECT (%.2f)", ratio);
                        else if (ratio > 0.5 && ratio < 1.5) { settings.cameraSign = -settings.cameraSign; msg = String.format(Locale.US, "Camera sign was WRONG (%.2f): flipped. Options to save, then restart.", ratio); }
                        else msg = String.format(Locale.US, "Unclear (%.2f): robot slipped or the lock changed. Try again.", ratio);
                        signHeading = Double.NaN;
                    }
                }
            }
            if (press(1, gamepad1.y && !share)) {
                if (t.state != HiveTargetSelector.State.LOCKED || !Double.isFinite(t.errorDeg)) msg = "Need a LOCKED CELL";
                else if (offsetSet) msg = "Offset already set this run: save (Options) and restart to see it applied";
                else { settings.cameraYawOffsetDeg -= t.errorDeg; offsetSet = true; msg = String.format(Locale.US, "Yaw offset %.1f deg. Options to save, then restart.", settings.cameraYawOffsetDeg); }
            }
            if (share && press(2, gamepad1.dpad_up)) settings.cameraPitchDeg = (Double.isFinite(settings.cameraPitchDeg) ? settings.cameraPitchDeg : 0) + 1;
            if (share && press(3, gamepad1.dpad_down)) settings.cameraPitchDeg = (Double.isFinite(settings.cameraPitchDeg) ? settings.cameraPitchDeg : 0) - 1;
            if (share && press(4, gamepad1.dpad_right)) settings.cameraForwardIn += 0.5;
            if (share && press(5, gamepad1.dpad_left)) settings.cameraForwardIn -= 0.5;
            if (press(6, gamepad1.options)) msg = settings.save() ? "SAVED. Restart OpModes to use it." : "SAVE FAILED";

            telemetry.addData("Alliance (Square blue / Circle red)", alliance);
            telemetry.addData("Target", t.describe());
            telemetry.addData("Turret", turret.feedbackReady() ? String.format(Locale.US, "%.1f deg measured", turret.measuredDeg()) : turret.feedbackStatus());
            telemetry.addData("Lock stability", "%d state changes | error mean %.2f, spread %.2f deg over %d frames", lockChanges,
                    n > 0 ? sum / n : 0, n > 1 ? Math.sqrt(Math.max(0, sumSq / n - (sum / n) * (sum / n))) : 0, n);
            telemetry.addData("Camera sign / yaw offset", "%d / %.1f deg", settings.cameraSign, settings.cameraYawOffsetDeg);
            telemetry.addData("Pitch (Share + D-pad up/down)", Double.isFinite(settings.cameraPitchDeg) ? String.format(Locale.US, "%.0f deg", settings.cameraPitchDeg) : "NOT SET (no up/down CELL detection)");
            telemetry.addData("Lens ahead of turret axis (Share + D-pad L/R)", "%.1f in", settings.cameraForwardIn);
            telemetry.addLine("Cross = sign check (2 presses) | Triangle = yaw offset | Options = save");
            if (!msg.isEmpty()) telemetry.addLine(">> " + msg);
            telemetry.update();
        }
        turret.stop();
    }

    private boolean press(int i, boolean now) { boolean p = now && !was[i]; was[i] = now; return p; }
}
