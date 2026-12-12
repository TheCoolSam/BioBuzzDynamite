package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.scoring.FlightTimeTable;
import org.firstinspires.ftc.teamcode.scoring.ShotTable;

import java.util.List;
import java.util.Locale;

/**
 * Setup 9: Moving Shots (M2 + the switch). Nothing on the robot moves here: it only edits two saved files.
 *
 * <p><b>Page 1, flight times</b> (from slow-motion video of STATIONARY shots: count the frames from the ball leaving
 * the flywheel to it reaching the opening). Gamepad 1:
 * <ul>
 *   <li>Triangle: ball type. D-pad up/down: distance +-2 in (hold L1: +-0.5 in). Use the same distance the shot map
 *       uses (Setup 3 / the shot log's distance).</li>
 *   <li>D-pad right/left: +-1 video frame (hold L1: +-10). Create: video frame rate 120 / 240 / 480 / 960 fps.</li>
 *   <li>Cross: save this distance's flight time. Square: delete the row at this distance. R1: next saved row.</li>
 * </ul>
 * <p><b>Page 2, settings</b> (Options switches pages):
 * <ul>
 *   <li>Hold Triangle 1 s: moving shots ON/OFF (saved at once). OFF = the code shoots exactly as before.</li>
 *   <li>D-pad up/down: the highest validated speed (in/s). D-pad left/right: the acceleration limit (in/s^2).</li>
 *   <li>Square: "diagonal / turning-while-driving shots validated" yes/no. Circle: manual wrong-way guard 30 / 45 / off.</li>
 *   <li>Cross: save these settings.</li>
 * </ul>
 * Raise a limit only after the test order in doc/MOVING_SHOTS.md has passed at that speed.
 */
// Hidden from the Driver Hub list (Dec 2026, easier tuning): no shooting while moving this event (match/GameScope). Delete this line to show it again.
@com.qualcomm.robotcore.eventloop.opmode.Disabled
@TeleOp(name = "Setup 9: Moving Shots", group = "Setup")
public final class MovingShotSetupOpMode extends LinearOpMode {
    private static final int[] FPS = {120, 240, 480, 960};
    private final boolean[] was = new boolean[24];

    @Override
    public void runOpMode() {
        MatchSettings settings = MatchSettings.load();
        FlightTimeTable flights = MatchSettings.flightTimes();
        ShotTable shots = MatchSettings.shots();
        BallType type = BallType.POLLEN;
        double distance = 48;
        double[] ends = shots.rangeEnds(type);
        if (ends != null) distance = Math.round(ends[0]);
        int frames = 96, fpsIndex = 1, page = 1, rowCursor = -1;
        String note = "";
        double triangleSince = Double.NaN;

        telemetry.addLine("Setup 9: Moving Shots. Nothing moves. Press START.");
        telemetry.addData("Moving shots", settings.movingShots ? "ON" : "OFF");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double now = getRuntime();
            boolean lb = gamepad1.left_bumper;
            if (edge(0, gamepad1.options)) { page = page == 1 ? 2 : 1; note = ""; }
            if (page == 1) {
                if (edge(1, gamepad1.y)) { type = type == BallType.POLLEN ? BallType.NECTAR : BallType.POLLEN; rowCursor = -1; }
                if (edge(2, gamepad1.dpad_up)) distance = Math.min(240, distance + (lb ? 0.5 : 2));
                if (edge(3, gamepad1.dpad_down)) distance = Math.max(8, distance - (lb ? 0.5 : 2));
                if (edge(4, gamepad1.dpad_right)) frames = Math.min(FPS[fpsIndex] * 2, frames + (lb ? 10 : 1));
                if (edge(5, gamepad1.dpad_left)) frames = Math.max(1, frames - (lb ? 10 : 1));
                if (edge(6, gamepad1.back)) {
                    double sec = frames / (double) FPS[fpsIndex];
                    fpsIndex = (fpsIndex + 1) % FPS.length;
                    frames = Math.max(1, (int) Math.round(sec * FPS[fpsIndex]));
                }
                double sec = frames / (double) FPS[fpsIndex];
                if (edge(7, gamepad1.a)) {
                    if (!flights.put(type, distance, sec)) note = String.format(Locale.US, "NOT SAVED: %.3f s at %.1f in is not plausible", sec, distance);
                    else note = MatchSettings.saveFlightTimes(flights) ? String.format(Locale.US, "Saved %s %.1f in = %.3f s", type, distance, sec)
                            : "COULD NOT SAVE: " + BringUpStorage.lastError();
                }
                if (edge(8, gamepad1.x)) {
                    boolean removed = flights.remove(type, distance);
                    note = !removed ? "no row at this distance" : MatchSettings.saveFlightTimes(flights) ? "Deleted the row" : "COULD NOT SAVE: " + BringUpStorage.lastError();
                }
                if (edge(9, gamepad1.right_bumper)) {
                    List<FlightTimeTable.Row> rows = flights.rows(type);
                    if (!rows.isEmpty()) {
                        rowCursor = (rowCursor + 1) % rows.size();
                        FlightTimeTable.Row r = rows.get(rowCursor);
                        distance = r.distanceIn;
                        frames = Math.max(1, (int) Math.round(r.flightSec * FPS[fpsIndex]));
                    }
                }
                telemetry.addLine("PAGE 1: FLIGHT TIMES (Options: settings page)");
                telemetry.addData("Ball (Triangle)", type);
                telemetry.addData("Distance (D-pad up/down)", "%.1f in", distance);
                telemetry.addData("Flight (D-pad left/right)", "%d frames at %d fps (Create) = %.3f s", frames, FPS[fpsIndex], sec);
                telemetry.addData("Saved now", flights.describe(type));
                double[] e = shots.rangeEnds(type);
                telemetry.addData("Shot map covers", e == null ? "no shot map for " + type + " (Setup 3)" : String.format(Locale.US, "%.0f-%.0f in: measure at least both ends and the middle", e[0], e[1]));
                telemetry.addLine("Cross save | Square delete this distance | R1 next saved row");
            } else {
                if (gamepad1.y) {
                    if (Double.isNaN(triangleSince)) triangleSince = now;
                    else if (now - triangleSince > 1.0) {
                        triangleSince = Double.POSITIVE_INFINITY;   // once per hold
                        settings.movingShots = !settings.movingShots;
                        note = settings.save() ? "Moving shots " + (settings.movingShots ? "ON" : "OFF") + " (saved)" : "COULD NOT SAVE: " + BringUpStorage.lastError();
                    }
                } else triangleSince = Double.NaN;
                if (edge(10, gamepad1.dpad_up)) settings.maxMovingShotInPerSec = Math.min(60, settings.maxMovingShotInPerSec + 1);
                if (edge(11, gamepad1.dpad_down)) settings.maxMovingShotInPerSec = Math.max(0, settings.maxMovingShotInPerSec - 1);
                if (edge(12, gamepad1.dpad_right)) settings.maxShotAccelInPerSec2 = Math.min(200, settings.maxShotAccelInPerSec2 + 5);
                if (edge(13, gamepad1.dpad_left)) settings.maxShotAccelInPerSec2 = Math.max(5, settings.maxShotAccelInPerSec2 - 5);
                if (edge(14, gamepad1.a)) note = settings.save() ? "Saved" : "COULD NOT SAVE: " + BringUpStorage.lastError();
                if (edge(15, gamepad1.x)) settings.movingCombinedOk = !settings.movingCombinedOk;
                if (edge(16, gamepad1.b)) settings.manualWrongWayDeg = settings.manualWrongWayDeg <= 0 ? 30 : settings.manualWrongWayDeg < 40 ? 45 : 0;
                telemetry.addLine("PAGE 2: SETTINGS (Options: flight times page)");
                telemetry.addData("Moving shots (hold Triangle 1 s)", settings.movingShots ? "ON" : "OFF (shoots exactly as before)");
                telemetry.addData("Validated speed (D-pad up/down)", "%.0f in/s", settings.maxMovingShotInPerSec);
                telemetry.addData("Acceleration limit (D-pad left/right)", "%.0f in/s^2", settings.maxShotAccelInPerSec2);
                telemetry.addData("Diagonal / turning validated (Square)", settings.movingCombinedOk ? "YES" : "no (one direction at a time)");
                telemetry.addData("Manual wrong-way guard (Circle)", settings.manualWrongWayDeg > 0 ? String.format(Locale.US, "%.0f deg", settings.manualWrongWayDeg) : "OFF");
                telemetry.addData("Flight times saved", "POLLEN %d, NECTAR %d rows", flights.size(BallType.POLLEN), flights.size(BallType.NECTAR));
                telemetry.addLine("Cross saves these. Raise a limit only after the robot test at that speed passed.");
            }
            if (!note.isEmpty()) telemetry.addLine(note);
            telemetry.update();
            idle();
        }
    }

    private boolean edge(int i, boolean now) { boolean p = now && !was[i]; was[i] = now; return p; }
}
