package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.scoring.BallColorClassifier;

import java.util.Locale;

/**
 * Teaches the color sensor what pollen and nectar look like (about 3 minutes). Nothing moves.
 *
 * <ol>
 *   <li>Ball path empty: press X (records the empty reading for 1 s).</li>
 *   <li>D-pad up/down picks POLLEN / NECTAR RED / NECTAR BLUE. Hold that ball against the sensor hole on the
 *       ramp wall and press A. Turn the ball a little and press A again. 3 to 5 presses per ball.</li>
 *   <li>Press Y: checks the colours are clearly different, saves to the Control Hub, then shows the live
 *       answer so you can test every ball. B clears the selected ball's samples.</li>
 * </ol>
 * Only teach the nectar colours you have; at least one nectar and the pollen are needed.
 */
@TeleOp(name = "Setup 2: Color Sensor Teach", group = "Setup")
public final class ColorTeachOpMode extends LinearOpMode {
    private static final boolean POLLEN_ONLY = org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY;
    /** Pollen-only events teach just the pollen ball (the sensor then only has to tell "ball" from "no ball"). */
    private static final String[] CLASSES = POLLEN_ONLY ? new String[]{"pollen"} : new String[]{"pollen", "nectar red", "nectar blue"};
    private static final BallType[] TYPES = POLLEN_ONLY ? new BallType[]{BallType.POLLEN} : new BallType[]{BallType.POLLEN, BallType.NECTAR, BallType.NECTAR};

    @Override
    public void runOpMode() {
        org.firstinspires.ftc.teamcode.robot.BulkReads.auto(hardwareMap);   // one bulk read per hub, refreshed automatically
        BallColorSensor sensor = new BallColorSensor(null);
        String status;
        try { sensor.initialize(hardwareMap); status = "Sensor OK"; }
        catch (RuntimeException e) { status = "No color sensor named \"" + BallColorSensor.NAME + "\" (REV Color Sensor V3) in the configuration"; }
        telemetry.addLine(status);
        telemetry.addLine("COLOR SENSOR TEACH (about 2 minutes, nothing moves)");
        telemetry.addLine("Teaches the sensor what 'no ball' and 'a pollen ball' look like.");
        telemetry.addLine("You need: one pollen ball, and the ball path EMPTY.");
        telemetry.addLine("Press START (the play button), then follow STEP 1, 2, 3 on screen.");
        telemetry.update();
        waitForStart();
        if (status.startsWith("No")) { while (opModeIsActive()) { telemetry.addLine(status); telemetry.update(); idle(); } return; }

        BallColorClassifier.Teacher teacher = new BallColorClassifier.Teacher();
        BallColorClassifier built = BringUpStorage.colors();
        int selected = 0, emptyCount = 0;
        boolean pa = false, pb = false, px = false, py = false, pu = false, pd = false;
        String message = built != null ? "Loaded the saved colours. Re-teach to replace them." : "STEP 1: take every ball out of the robot, then press SQUARE.";

        while (opModeIsActive()) {
            BallColorClassifier.Sample s = sensor.read();
            if (gamepad1.dpad_up && !pu) selected = (selected + CLASSES.length - 1) % CLASSES.length;
            if (gamepad1.dpad_down && !pd) selected = (selected + 1) % CLASSES.length;
            if (gamepad1.x && !px) {
                for (int i = 0; i < 25 && opModeIsActive(); i++) { teacher.addEmpty(sensor.read().distanceMm); emptyCount++; sleep(40); }
                message = POLLEN_ONLY ? "Empty recorded. STEP 2: hold the POLLEN ball against the sensor hole, press CROSS. Do it 3-5 times, turning the ball a little each time."
                        : "Empty recorded. Step 2: pick a ball with the D-pad, hold it at the hole, press Cross.";
            }
            if (gamepad1.a && !pa) {
                double r = 0, g = 0, b = 0, d = 0;
                int n = 10;
                for (int i = 0; i < n && opModeIsActive(); i++) { BallColorClassifier.Sample k = sensor.read(); r += k.r; g += k.g; b += k.b; d += k.distanceMm; sleep(20); }
                BallColorClassifier.Sample ball = new BallColorClassifier.Sample(r / n, g / n, b / n, d / n);
                com.qualcomm.robotcore.util.RobotLog.ii("ColorTeach", "%s r %.4f g %.4f b %.4f distance %.1f mm, empty %.1f mm",
                        CLASSES[selected], ball.r, ball.g, ball.b, ball.distanceMm, teacher.emptyMm());
                if (emptyCount == 0) message = "Record empty first: take the ball away, press Square.";
                else if (!teacher.looksLikeBall(ball)) message = String.format(Locale.US,
                        "NOT COUNTED: %.0f mm, about the same as empty (%.0f mm). Hold the ball closer, press Cross again.", ball.distanceMm, teacher.emptyMm());
                else {
                    teacher.add(CLASSES[selected], TYPES[selected], ball);
                    message = String.format(Locale.US, "Got %s sample %d. Turn the ball a little, press CROSS again (3-5 total). Then STEP 3: press TRIANGLE to save.",
                            CLASSES[selected], teacher.count(CLASSES[selected]));
                }
            }
            if (gamepad1.b && !pb) {
                BallColorClassifier.Teacher fresh = new BallColorClassifier.Teacher();
                teacher = fresh; emptyCount = 0;
                message = "Cleared everything. Start again with Square (empty).";
            }
            if (gamepad1.y && !py) {
                try {
                    built = teacher.build(!POLLEN_ONLY);
                    message = BringUpStorage.write(BringUpStorage.COLORS, built.toText())
                            ? "SAVED! Check: hold the ball at the hole -> 'Reads as' says POLLEN. Take it away -> 'no ball'. Then press STOP. Done." : "Built, but saving FAILED (see log).";
                } catch (RuntimeException e) {
                    message = "Not saved: " + e.getMessage();
                    com.qualcomm.robotcore.util.RobotLog.ii("ColorTeach", message);
                }
            }
            pa = gamepad1.a; pb = gamepad1.b; px = gamepad1.x; py = gamepad1.y; pu = gamepad1.dpad_up; pd = gamepad1.dpad_down;

            telemetry.addLine(message);
            telemetry.addLine();
            for (int i = 0; i < CLASSES.length; i++)
                telemetry.addData((i == selected ? ">> " : "   ") + CLASSES[i], "%d samples", teacher.count(CLASSES[i]));
            telemetry.addData("Empty readings", emptyCount);
            telemetry.addData("Live", "r %.3f  g %.3f  b %.3f  distance %.0f mm", s.r, s.g, s.b, s.distanceMm);
            if (built != null) {
                BallType t = POLLEN_ONLY ? (built.present(s) ? BallType.POLLEN : null) : built.classify(s);
                telemetry.addData("Reads as", built.present(s) ? (t == null ? "BALL, UNKNOWN COLOUR" : t.toString()) : "no ball");
                telemetry.addData("Saved", built.describe());
            }
            telemetry.addLine(POLLEN_ONLY ? "SQUARE = record empty | CROSS = record pollen | TRIANGLE = save | CIRCLE = start over"
                    : "Square empty | D-pad pick ball | Cross sample | Triangle build+save | Circle clear");
            telemetry.update();
        }
    }
}
