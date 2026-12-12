package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Partner auto: drive out of the starting area, then (optionally) drive back to park. Timed, no sensors.
 *
 * <p>Give this ONE file to an alliance partner. It does not use any other file from our project.
 * Copy it into their TeamCode folder ({@code TeamCode/src/main/java/org/firstinspires/ftc/teamcode/}),
 * change the settings below, and build.
 *
 * <p>Setup, once:
 * <ol>
 *   <li>Set the motor names to match their Robot Configuration. For a 2-motor (tank) robot, set
 *       BACK_LEFT and BACK_RIGHT to "" and use FRONT_LEFT/FRONT_RIGHT for the left and right motors.</li>
 *   <li>Robot on blocks, run it: every wheel must spin to drive FORWARD on leg 1. If a wheel spins
 *       backwards, flip its *_REVERSED setting.</li>
 *   <li>On the floor, set LEG1_SECONDS so the robot fully leaves the starting area. Set LEG2_SECONDS
 *       (0 = no second leg) to come back and park.</li>
 * </ol>
 *
 * <p>At the field, during INIT (no code changes needed):
 * <ul>
 *   <li>D-pad up / down: start delay +1 s / -1 s (wait for the partner robot to get out of the way).</li>
 *   <li>D-pad left / right: leg 1 strafes left / right instead of driving forward (mecanum only).</li>
 *   <li>Y: leg 1 forward. A: leg 1 backward.</li>
 *   <li>X: second leg on / off.</li>
 * </ul>
 * Leg 2 always drives the opposite way to leg 1.
 */
// Hidden on OUR Driver Hub. When you give this file to a partner, delete the next line.
@com.qualcomm.robotcore.eventloop.opmode.Disabled
@Autonomous(name = "Partner Leave Auto", group = "Partner")
public class PartnerLeaveAuto extends LinearOpMode {

    // ------------------------------------------------------------------ SETTINGS: change these
    private static final String FRONT_LEFT = "frontLeft";
    private static final String FRONT_RIGHT = "frontRight";
    private static final String BACK_LEFT = "backLeft";     // "" if the robot has only 2 drive motors
    private static final String BACK_RIGHT = "backRight";   // "" if the robot has only 2 drive motors

    // Typical mecanum: the left side is reversed. Check on blocks.
    private static final boolean FRONT_LEFT_REVERSED = true;
    private static final boolean BACK_LEFT_REVERSED = true;
    private static final boolean FRONT_RIGHT_REVERSED = false;
    private static final boolean BACK_RIGHT_REVERSED = false;

    private static final double DRIVE_POWER = 0.4;       // 0..1. Keep it slow so the distance is repeatable.
    private static final double LEG1_SECONDS = 1.2;      // long enough to fully leave the starting area
    private static final double LEG2_SECONDS = 0.0;      // 0 = stay where leg 1 ended; >0 = drive back to park
    private static final double PAUSE_SECONDS = 0.5;     // stop between the legs
    private static final double DEFAULT_DELAY_SECONDS = 0.0;
    // ------------------------------------------------------------------ end of settings

    private DcMotor fl, fr, bl, br;

    private enum Direction { FORWARD, BACKWARD, LEFT, RIGHT }

    @Override
    public void runOpMode() {
        org.firstinspires.ftc.teamcode.robot.BulkReads.auto(hardwareMap);   // one bulk read per hub, refreshed automatically
        fl = motor(FRONT_LEFT, FRONT_LEFT_REVERSED);
        fr = motor(FRONT_RIGHT, FRONT_RIGHT_REVERSED);
        bl = motor(BACK_LEFT, BACK_LEFT_REVERSED);
        br = motor(BACK_RIGHT, BACK_RIGHT_REVERSED);
        boolean mecanum = bl != null && br != null;

        double delay = DEFAULT_DELAY_SECONDS;
        Direction leg1 = Direction.FORWARD;
        boolean secondLeg = LEG2_SECONDS > 0;
        boolean up = false, down = false, x = false;

        while (opModeInInit()) {
            if (gamepad1.dpad_up && !up) delay = Math.min(25, delay + 1);
            if (gamepad1.dpad_down && !down) delay = Math.max(0, delay - 1);
            if (gamepad1.y) leg1 = Direction.FORWARD;
            if (gamepad1.a) leg1 = Direction.BACKWARD;
            if (mecanum && gamepad1.dpad_left) leg1 = Direction.LEFT;
            if (mecanum && gamepad1.dpad_right) leg1 = Direction.RIGHT;
            if (gamepad1.x && !x && LEG2_SECONDS > 0) secondLeg = !secondLeg;
            up = gamepad1.dpad_up;
            down = gamepad1.dpad_down;
            x = gamepad1.x;

            telemetry.addData("Drive", mecanum ? "mecanum (4 motors)" : "tank (2 motors)");
            telemetry.addData("Start delay", "%.0f s   (D-pad up/down)", delay);
            telemetry.addData("Leg 1", "%s for %.1f s at %.0f%% power   (Y fwd, A back%s)",
                    leg1, LEG1_SECONDS, DRIVE_POWER * 100, mecanum ? ", D-pad left/right strafe" : "");
            telemetry.addData("Leg 2", LEG2_SECONDS <= 0 ? "none (LEG2_SECONDS is 0)"
                    : (secondLeg ? opposite(leg1) + " for " + LEG2_SECONDS + " s   (X to turn off)" : "off   (X to turn on)"));
            telemetry.update();
        }
        if (isStopRequested()) return;

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < delay) idle();

        drive(leg1, LEG1_SECONDS);
        if (secondLeg && opModeIsActive()) {
            stopAll();
            sleep((long) (PAUSE_SECONDS * 1000));
            drive(opposite(leg1), LEG2_SECONDS);
        }
        stopAll();
        telemetry.addLine("Done");
        telemetry.update();
    }

    private void drive(Direction d, double seconds) {
        double forward = 0, strafe = 0;
        switch (d) {
            case FORWARD: forward = DRIVE_POWER; break;
            case BACKWARD: forward = -DRIVE_POWER; break;
            case LEFT: strafe = -DRIVE_POWER; break;
            case RIGHT: strafe = DRIVE_POWER; break;
        }
        set(fl, forward + strafe);
        set(fr, forward - strafe);
        set(bl, forward - strafe);
        set(br, forward + strafe);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < seconds) {
            telemetry.addData("Driving", "%s %.1f / %.1f s", d, t.seconds(), seconds);
            telemetry.update();
        }
        stopAll();
    }

    private static Direction opposite(Direction d) {
        switch (d) {
            case FORWARD: return Direction.BACKWARD;
            case BACKWARD: return Direction.FORWARD;
            case LEFT: return Direction.RIGHT;
            default: return Direction.LEFT;
        }
    }

    private DcMotor motor(String name, boolean reversed) {
        if (name == null || name.isEmpty()) return null;
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setPower(0);
        return m;
    }

    private static void set(DcMotor m, double power) {
        if (m != null) m.setPower(Math.max(-1, Math.min(1, power)));
    }

    private void stopAll() {
        set(fl, 0);
        set(fr, 0);
        set(bl, 0);
        set(br, 0);
    }
}
