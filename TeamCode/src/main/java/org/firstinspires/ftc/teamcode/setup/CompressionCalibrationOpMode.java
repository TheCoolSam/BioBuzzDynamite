package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.scoring.CompressionController;
import org.firstinspires.ftc.teamcode.scoring.ShooterCalibrationStorage;

import java.util.Locale;

/**
 * Compression Calibration: pollen and nectar settings by the MEASURED GAP, not by guessing servo numbers.
 *
 * <p>Gamepad 1. Flywheel off, hands clear of the plate except to measure.
 * <ol>
 *   <li>D-pad left/right jog (up/down fine). Find the safe ends of the plate's travel: Square = end A, Circle = end B.
 *       Nothing is ever sent outside them afterwards.</li>
 *   <li>Jog to the pollen setting, press Triangle. Measure the gap (calipers / gauge) and enter it: Share + D-pad
 *       up/down (0.5 mm). Same for nectar with Cross.</li>
 *   <li>R1 moves pollen to nectar and back over and over. Each arrival ESTIMATE rumbles; Share + D-pad left/right
 *       changes the settling time until the rumble comes when the plate has really stopped (watch it, or film it in
 *       slow motion). Re-measure both gaps to check repeatability.</li>
 *   <li>Options saves (only when everything is set). The TeleOp and the autos use it after a restart.</li>
 * </ol>
 */
// Hidden from the Driver Hub list (Dec 2026, easier tuning): compression is set on BIOBUZZ Tuning page 3. Delete this line to show it again.
@com.qualcomm.robotcore.eventloop.opmode.Disabled
@TeleOp(name = "Setup 5: Compression Calibration", group = "Setup")
public final class CompressionCalibrationOpMode extends LinearOpMode {
    private final boolean[] was = new boolean[12];
    private double endA = Double.NaN, endB = Double.NaN;

    private void ends(CompressionController.Calibration c) {
        if (Double.isFinite(endA) && Double.isFinite(endB)) { c.safeMin = Math.min(endA, endB); c.safeMax = Math.max(endA, endB); }
    }

    @Override
    public void runOpMode() {
        org.firstinspires.ftc.teamcode.robot.BulkReads.auto(hardwareMap);   // one bulk read per hub, refreshed automatically
        Servo s;
        try { s = hardwareMap.get(Servo.class, "compression"); } catch (RuntimeException e) { s = null; }
        CompressionController.Calibration c = CompressionController.Calibration.fromText(BringUpStorage.read(MatchSettings.COMPRESSION_FILE));
        if (c.revision != CompressionController.Calibration.REVISION) {
            c = new CompressionController.Calibration();
            ShooterCalibrationStorage.Data bench = ShooterCalibrationStorage.load();
            c.pollenPosition = bench.pollenCompression;   // start from the bench values so the plate does not jump
            c.nectarPosition = bench.nectarCompression;
        }
        if (s instanceof PwmControl) ((PwmControl) s).setPwmRange(MatchTurret.AXON);
        telemetry.addData("Servo \"compression\"", s == null ? "MISSING" : "ok");
        telemetry.addLine("Flywheel off, hands clear. START.");
        telemetry.update();
        waitForStart();
        if (s == null) return;
        double cmd = Double.isFinite(c.nectarPosition) ? c.nectarPosition : 0.5;
        s.setPosition(cmd);
        boolean cycling = false, toPollen = true, lastPollen = true;
        double rumbleAt = Double.NaN;
        String msg = "";
        while (opModeIsActive()) {
            boolean share = gamepad1.back;
            double now = getRuntime();
            if (!share && !cycling) {
                double d = gamepad1.dpad_left ? -0.003 : gamepad1.dpad_right ? 0.003 : gamepad1.dpad_down ? -0.001 : gamepad1.dpad_up ? 0.001 : 0;
                if (d != 0) { cmd = Math.max(0, Math.min(1, cmd + d)); s.setPosition(cmd); }
            }
            if (press(0, gamepad1.x && !share)) { endA = cmd; ends(c); msg = "End A saved"; }
            if (press(1, gamepad1.b && !share)) { endB = cmd; ends(c); msg = "End B saved"; }
            if (press(2, gamepad1.y && !share)) { c.pollenPosition = cmd; lastPollen = true; msg = "Pollen setting = " + f(cmd) + ". Now measure the gap and enter it."; }
            if (press(3, gamepad1.a && !share)) { c.nectarPosition = cmd; lastPollen = false; msg = "Nectar setting = " + f(cmd) + ". Now measure the gap and enter it."; }
            if (share && press(4, gamepad1.dpad_up)) { if (lastPollen) c.pollenGapMm = gap(c.pollenGapMm) + 0.5; else c.nectarGapMm = gap(c.nectarGapMm) + 0.5; }
            if (share && press(5, gamepad1.dpad_down)) { if (lastPollen) c.pollenGapMm = Math.max(0, gap(c.pollenGapMm) - 0.5); else c.nectarGapMm = Math.max(0, gap(c.nectarGapMm) - 0.5); }
            if (share && press(6, gamepad1.dpad_right)) c.fullMoveSec = Math.min(2.5, (Double.isFinite(c.fullMoveSec) ? c.fullMoveSec : 0.3) + 0.05);
            if (share && press(7, gamepad1.dpad_left)) c.fullMoveSec = Math.max(0.05, (Double.isFinite(c.fullMoveSec) ? c.fullMoveSec : 0.3) - 0.05);
            if (press(8, gamepad1.right_bumper)) { cycling = !cycling; rumbleAt = Double.NaN; }
            if (cycling && c.usable()) {
                if (Double.isNaN(rumbleAt) || now >= rumbleAt + 0.6) {
                    double from = cmd;
                    cmd = toPollen ? c.pollenPosition : c.nectarPosition;
                    s.setPosition(cmd);
                    rumbleAt = now + c.settleSec(cmd - from);
                    toPollen = !toPollen;
                }
                if (Double.isFinite(rumbleAt) && now >= rumbleAt && now < rumbleAt + 0.05) gamepad1.rumble(200);
            } else if (cycling) { cycling = false; msg = "Set both ends, both settings and the settling time first."; }
            if (press(9, gamepad1.options)) {
                String p = c.problems();
                if (!p.isEmpty()) msg = "NOT SAVED: " + p;
                else if (!Double.isFinite(c.pollenGapMm) || !Double.isFinite(c.nectarGapMm)) msg = "NOT SAVED: enter both measured gaps";
                else { c.verified = true; msg = BringUpStorage.write(MatchSettings.COMPRESSION_FILE, c.toText()) ? "SAVED. Restart the TeleOp / auto to use it." : "SAVE FAILED: " + BringUpStorage.lastError(); }
            }
            telemetry.addData("Servo", "%.3f%s", cmd, cycling ? "  (R1 cycling)" : "");
            telemetry.addData("Safe range (Square / Circle)", "%s .. %s", f(c.safeMin), f(c.safeMax));
            telemetry.addData("Pollen (Triangle)", "%s, gap %s mm", f(c.pollenPosition), f(c.pollenGapMm));
            telemetry.addData("Nectar (Cross)", "%s, gap %s mm", f(c.nectarPosition), f(c.nectarGapMm));
            telemetry.addData("Entering gap for", lastPollen ? "POLLEN (Share + D-pad up/down)" : "NECTAR (Share + D-pad up/down)");
            telemetry.addData("Settling time, full move", "%s s (Share + D-pad left/right)", f(c.fullMoveSec));
            telemetry.addData("Status", c.problems().isEmpty() ? "ready to save (Options)" : c.problems());
            if (!msg.isEmpty()) telemetry.addLine(">> " + msg);
            telemetry.update();
        }
    }

    private boolean press(int i, boolean now) { boolean p = now && !was[i]; was[i] = now; return p; }
    private static double gap(double v) { return Double.isFinite(v) ? v : 0; }
    private static String f(double v) { return Double.isFinite(v) ? String.format(Locale.US, "%.3f", v) : "-"; }
}
