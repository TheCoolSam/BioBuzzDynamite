package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.robot.FlywheelPair;
import org.firstinspires.ftc.teamcode.scoring.BallColorClassifier;
import org.firstinspires.ftc.teamcode.turret.TurretHardwareConfig;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Robot self-check (about 2 minutes). Finds wiring, naming and direction mistakes before they cost an hour.
 *
 * <ul>
 *   <li>A: device check, nothing moves. Every configured name, Pinpoint, Limelight, color sensor, battery.</li>
 *   <li>X: mechanism check, ROBOT ON BLOCKS. Each drive wheel, intake, transfer, flywheel(s), feeder spin
 *       briefly; encoders must count the right way. Watch that each wheel turns "forward".</li>
 *   <li>Y: floor check, 1 m of clear floor. Short forward, strafe-left and turn-left pushes measured by the
 *       Pinpoint: shows direction mistakes and how much the robot drifts sideways or turns while driving.</li>
 * </ul>
 * Every line ends in PASS, WARN or FAIL with what to fix.
 */
@TeleOp(name = "Setup 1: Robot Self-Check", group = "Setup")
public final class RobotSelfCheckOpMode extends LinearOpMode {
    private final Map<String, String> results = new LinkedHashMap<String, String>();
    private static final String[] DRIVE = {PedroConstants.FRONT_LEFT_MOTOR, PedroConstants.BACK_LEFT_MOTOR,
            PedroConstants.FRONT_RIGHT_MOTOR, PedroConstants.BACK_RIGHT_MOTOR};

    @Override
    public void runOpMode() {
        org.firstinspires.ftc.teamcode.robot.BulkReads.auto(hardwareMap);   // one bulk read per hub, refreshed automatically
        telemetry.addLine("A: devices (nothing moves)");
        telemetry.addLine("X: mechanisms, ROBOT ON BLOCKS");
        telemetry.addLine("Y: floor drive check, 1 m clear floor");
        telemetry.update();
        waitForStart();
        boolean pa = false, px = false, py = false;
        while (opModeIsActive()) {
            if (gamepad1.a && !pa) devices();
            if (gamepad1.x && !px) mechanisms();
            if (gamepad1.y && !py) floor();
            pa = gamepad1.a; px = gamepad1.x; py = gamepad1.y;
            show("A devices | X mechanisms (on blocks) | Y floor drive");
            idle();
        }
        stopAll();
    }

    private void show(String header) {
        telemetry.addLine(header);
        for (Map.Entry<String, String> e : results.entrySet()) telemetry.addData(e.getKey(), e.getValue());
        telemetry.update();
    }

    private void put(String k, String v) { results.put(k, v); }

    // ------------------------------------------------------------------ A: devices
    private void devices() {
        results.clear();
        for (String n : DRIVE) presence(DcMotor.class, n, "drive motor");
        presence(DcMotor.class, "flywheel", "flywheel motor");
        presence(DcMotor.class, FlywheelPair.SECOND_NAME, "second flywheel motor (optional)");
        presence(DcMotor.class, "intake", "intake motor");
        presence(DcMotor.class, "transfer", "transfer motor");
        try { hardwareMap.get(CRServo.class, "feeder"); put("feeder", "PASS"); }
        catch (RuntimeException e) { put("feeder", "WARN: no feeder configured. OK: the transfer feeds the flywheel instead."); }
        presence(Servo.class, "hood", "hood servo");
        presence(Servo.class, "compression", "compression servo");
        presence(TurretHardwareConfig.SERVO_NAME, "turret yaw servo");
        try {
            AnalogInput fb = hardwareMap.get(AnalogInput.class, TurretHardwareConfig.ENCODER_NAME);
            double v = fb.getVoltage();
            put(TurretHardwareConfig.ENCODER_NAME, v > 0.05 && v < fb.getMaxVoltage() - 0.05
                    ? String.format(Locale.US, "PASS (%.3f V; turn the turret by hand: it should change)", v)
                    : String.format(Locale.US, "WARN: %.3f V at a rail. Check the Axon feedback wire.", v));
        } catch (RuntimeException e) {
            put(TurretHardwareConfig.ENCODER_NAME, "OK to skip (BIOBUZZ Match does not use it): no '" + TurretHardwareConfig.ENCODER_NAME
                    + "' (Analog Input) in the configuration. Plug the turret Axon's 4th (feedback) wire into an analog port.");
        }
        put("Turret config", TurretHardwareConfig.BACKEND.toString().equals("UNSELECTED")
                ? "WARN: turret backend not chosen yet. Run 'Turret Hardware Bench' first." : "PASS");
        put("Pedro config", PedroConstants.HARDWARE_AND_TUNING_CONFIRMED ? "PASS"
                : "WARN: Pedro not tuned yet. Run AutoTune (doc/PEDRO_AUTOTUNE_GUIDE.md).");
        try {
            GoBildaPinpointDriver p = hardwareMap.get(GoBildaPinpointDriver.class, PedroConstants.PINPOINT_NAME);
            p.update();
            GoBildaPinpointDriver.DeviceStatus st = p.getDeviceStatus();
            put("Pinpoint", st == GoBildaPinpointDriver.DeviceStatus.READY ? "PASS (READY)"
                    : "FAIL: status " + st + ". Check the I2C cable and that both pods are plugged in.");
        } catch (RuntimeException e) { put("Pinpoint", "FAIL: no '" + PedroConstants.PINPOINT_NAME + "' (goBILDA Pinpoint) in the configuration"); }
        try {
            Limelight3A ll = hardwareMap.get(Limelight3A.class, "limelight");
            ll.pipelineSwitch(0);
            ll.start();
            LLResult r = null;
            for (int i = 0; i < 20 && opModeIsActive(); i++) { r = ll.getLatestResult(); if (r != null && r.isValid()) break; sleep(50); }
            put("Limelight", r == null ? "FAIL: no data. USB-C cable / power?"
                    : (r.isValid() ? String.format(Locale.US, "PASS (sees a tag, tx %.1f)", r.getTx()) : "PASS (connected; show it an AprilTag to check aiming)"));
            ll.stop();
        } catch (RuntimeException e) { put("Limelight", "FAIL: no 'limelight' (Limelight 3A) in the configuration"); }
        try {
            BallColorSensor c = new BallColorSensor(BringUpStorage.colors());
            c.initialize(hardwareMap);
            BallColorClassifier.Sample s = c.read();
            put("Color sensor", !Double.isFinite(s.distanceMm) ? "FAIL: no distance reading"
                    : String.format(Locale.US, "PASS (%.0f mm, %s)", s.distanceMm, c.taught() ? "taught" : "NOT TAUGHT: run Setup 2"));
        } catch (RuntimeException e) { put("Color sensor", "FAIL: no '" + BallColorSensor.NAME + "' (REV Color Sensor V3) in the configuration"); }
        double volts = 0;
        for (VoltageSensor v : hardwareMap.voltageSensor) volts = Math.max(volts, v.getVoltage());
        put("Battery", volts >= 12.5 ? String.format(Locale.US, "PASS (%.2f V)", volts)
                : String.format(Locale.US, "WARN: %.2f V. Charge before tuning (speeds depend on it).", volts));
        put("Shot map", String.format(Locale.US, "pollen %d / nectar %d distances%s",
                BringUpStorage.shotPoints(org.firstinspires.ftc.teamcode.planning.pickup.BallType.POLLEN),
                BringUpStorage.shotPoints(org.firstinspires.ftc.teamcode.planning.pickup.BallType.NECTAR),
                BringUpStorage.launcher() == null ? " | hood stops NOT measured (Setup 3, step 1)" : ""));
    }

    private void presence(Class<?> type, String name, String what) {
        try { hardwareMap.get(type, name); put(name, "PASS"); }
        catch (RuntimeException e) { put(name, "FAIL: no '" + name + "' (" + what + ") in the robot configuration"); }
    }

    private void presence(String name, String what) {
        boolean found = false;
        for (Class<?> c : new Class<?>[]{Servo.class, CRServo.class, AnalogInput.class})
            try { hardwareMap.get(c, name); found = true; break; } catch (RuntimeException ignored) { }
        put(name, found ? "PASS" : "FAIL: no '" + name + "' (" + what + ") in the robot configuration");
    }

    // ------------------------------------------------------------------ X: mechanisms on blocks
    private void mechanisms() {
        results.clear();
        for (int i = 0; i < DRIVE.length; i++) {
            DcMotor.Direction dir = DriveDirections.reversed()[i] ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD;
            spin(DRIVE[i], dir, 0.3, 0.6, "should roll the robot FORWARD (on blocks: top of the wheel moves forward)");
        }
        spin("intake", DcMotor.Direction.FORWARD, 0.5, 0.6, "should pull balls IN");
        spin("transfer", DcMotor.Direction.FORWARD, 0.5, 0.6, "should move balls UP");
        try {
            FlywheelPair f = FlywheelPair.map(hardwareMap, "flywheel", FlywheelPair.SECOND_NAME);
            f.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            f.setPower(0.35);
            sleep(1200);
            double v1 = f.first().getVelocity();
            String second = "";
            if (f.hasSecond()) {
                DcMotorEx s2 = hardwareMap.get(DcMotorEx.class, FlywheelPair.SECOND_NAME);
                double v2 = s2.getVelocity();
                second = Math.abs(v2) < 0.25 * Math.abs(v1) ? " | WARN: second motor encoder reads ~0 (cable?)"
                        : (Math.signum(v2) != Math.signum(v1) ? " | FAIL: motors fight (flip FlywheelPair.SECOND_OPPOSITE)" : " | both motors agree");
            }
            f.setPower(0);
            put("flywheel", v1 > 200 ? String.format(Locale.US, "PASS (%.0f ticks/s%s)", v1, second)
                    : v1 < -200 ? "FAIL: spins backwards in the code's direction (flip the flywheel direction)" + second
                    : "FAIL: encoder not counting (cable?) or motor not spinning" + second);
        } catch (RuntimeException e) { put("flywheel", "FAIL: " + e.getMessage()); }
        try {
            CRServo feeder = hardwareMap.get(CRServo.class, "feeder");
            feeder.setPower(0.5); sleep(500); feeder.setPower(0);
            put("feeder", "CHECK: did it push toward the flywheel? If not, flip feederReverse.");
        } catch (RuntimeException e) { put("feeder", "WARN: no feeder (transfer feeds instead)"); }
        stopAll();
    }

    private void spin(String name, DcMotor.Direction dir, double power, double sec, String expect) {
        try {
            DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
            m.setDirection(dir);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setPower(power);
            sleep((long) (sec * 1000));
            int ticks = m.getCurrentPosition();
            m.setPower(0);
            double amps = m.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS);
            String enc = ticks > 20 ? "encoder +" + ticks : ticks < -20 ? "encoder " + ticks + " (counts backwards)" : "no encoder counts";
            put(name, "CHECK: " + expect + " | " + enc + String.format(Locale.US, " | %.1f A", amps));
        } catch (RuntimeException e) { put(name, "FAIL: " + e.getMessage()); }
    }

    // ------------------------------------------------------------------ Y: floor
    private void floor() {
        results.clear();
        GoBildaPinpointDriver p;
        try { p = hardwareMap.get(GoBildaPinpointDriver.class, PedroConstants.PINPOINT_NAME); }
        catch (RuntimeException e) { put("Floor check", "FAIL: no Pinpoint"); return; }
        List<DcMotor> m = new ArrayList<DcMotor>();
        boolean[] rev = DriveDirections.reversed();
        try {
            for (int i = 0; i < 4; i++) { DcMotor d = hardwareMap.get(DcMotor.class, DRIVE[i]); d.setDirection(rev[i] ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD); d.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); m.add(d); }
        } catch (RuntimeException e) { put("Floor check", "FAIL: " + e.getMessage()); return; }
        // fl, bl, fr, br powers for forward / strafe left / turn left (robot-centric, standard mecanum)
        test(p, m, "Forward", new double[]{0.3, 0.3, 0.3, 0.3}, 0);
        test(p, m, "Strafe left", new double[]{-0.3, 0.3, 0.3, -0.3}, 1);
        test(p, m, "Turn left", new double[]{-0.3, -0.3, 0.3, 0.3}, 2);
        for (DcMotor d : m) d.setPower(0);
    }

    private void test(GoBildaPinpointDriver p, List<DcMotor> m, String name, double[] pw, int kind) {
        if (!opModeIsActive()) return;
        p.resetPosAndIMU();
        sleep(300);
        p.update();
        for (int i = 0; i < 4; i++) m.get(i).setPower(pw[i]);
        sleep(600);
        for (DcMotor d : m) d.setPower(0);
        sleep(400);
        p.update();
        double x = p.getPosX(DistanceUnit.INCH), y = p.getPosY(DistanceUnit.INCH), h = p.getHeading(AngleUnit.DEGREES);
        String r;
        if (kind == 0) {
            r = x > 2 ? String.format(Locale.US, "PASS: %.1f in forward, drifted %.1f in sideways (%.0f %%), turned %.1f deg",
                    x, y, 100 * Math.abs(y) / Math.max(1e-6, x), h) : String.format(Locale.US, "FAIL: moved x %.1f y %.1f: wheel directions wrong, or the two Pinpoint pod plugs are swapped", x, y);
        } else if (kind == 1) {
            r = y > 2 ? String.format(Locale.US, "PASS: %.1f in left, drifted %.1f in fore/aft (%.0f %%), turned %.1f deg",
                    y, x, 100 * Math.abs(x) / Math.max(1e-6, y), h) : String.format(Locale.US, "FAIL: moved x %.1f y %.1f: strafe wrong (wheel directions or roller orientation)", x, y);
        } else {
            r = h > 5 ? String.format(Locale.US, "PASS: turned %.0f deg left, slid %.1f in", h, Math.hypot(x, y))
                    : String.format(Locale.US, "FAIL: heading changed %.1f deg (Pinpoint IMU or wheel directions)", h);
        }
        put(name, r);
        show("Floor check running...");
        sleep(400);
    }

    private void stopAll() {
        for (String n : DRIVE) try { hardwareMap.get(DcMotor.class, n).setPower(0); } catch (RuntimeException ignored) { }
        for (String n : new String[]{"intake", "transfer", "flywheel", FlywheelPair.SECOND_NAME})
            try { hardwareMap.get(DcMotor.class, n).setPower(0); } catch (RuntimeException ignored) { }
        try { hardwareMap.get(CRServo.class, "feeder").setPower(0); } catch (RuntimeException ignored) { }
    }
}
