package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.auto.SimpleAutoStorage;
import org.firstinspires.ftc.teamcode.match.AllianceColor;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.robot.FlywheelPair;
import org.firstinspires.ftc.teamcode.scoring.FlywheelAutoTuner;
import org.firstinspires.ftc.teamcode.scoring.ShooterCalibrationStorage;
import org.firstinspires.ftc.teamcode.scoring.ShotTable;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * All match tuning in one place, gamepad 1, in page order. L1/R1 change page; the screen says what each button
 * does. Everything saves on the Control Hub and is used by "BIOBUZZ Match" and the BIOBUZZ autos.
 */
@TeleOp(name = "BIOBUZZ Tuning", group = "Competition")
public final class MatchTuningOpMode extends HostedOpMode {
    private final org.firstinspires.ftc.teamcode.robot.LoopTimer loopTimer = new org.firstinspires.ftc.teamcode.robot.LoopTimer();
    private static final String[] PAGES = {"1 MOTOR DIRECTIONS", "2 PINPOINT", "3 HOOD + COMPRESSION", "4 FLYWHEEL PIDF", "5 TURRET (old, skip: use Setup 4b)", "6 SHOTS (simple)", "7 COLOURS + PEDRO"};
    private static final String[] MOTORS = {PedroConstants.FRONT_LEFT_MOTOR, PedroConstants.BACK_LEFT_MOTOR,
            PedroConstants.FRONT_RIGHT_MOTOR, PedroConstants.BACK_RIGHT_MOTOR, "intake", "transfer", "flywheel"};
    private static final String[] KEYS = {"REVERSE_FRONT_LEFT", "REVERSE_BACK_LEFT", "REVERSE_FRONT_RIGHT", "REVERSE_BACK_RIGHT", "REVERSE_INTAKE", "REVERSE_TRANSFER"};
    private static final double MAX_RPM = 6500, POLLEN_TRAVEL = 0.35;

    private final List<String> missing = new ArrayList<String>();
    private final boolean[] was = new boolean[16], now = new boolean[16];
    private MatchSettings settings;
    private ShooterCalibrationStorage.Data bench;
    private ShotTable shots;
    private final DcMotor[] motors = new DcMotor[6];
    private final boolean[] reversed = new boolean[6];
    private FlywheelPair flywheel;
    private Servo hood, compression;
    private MatchTurret turret;
    private MatchOdometry odometry;
    private boolean turretOn, flywheelOn, velocityMode = true;
    private FlywheelAutoTuner tuner;
    private BallType ball = BallType.POLLEN;
    private int page, pick;
    private double rpm, shotRpm, shotHood, appliedI;
    private double[] podStart;
    private double testStart = Double.NaN, testAmps, testNext, testLast, jogSec, jogPower, checkYaw, checkTx;
    private int checkGroup = -2;
    private boolean testDone;
    private String msg = "", pedro;
    /** Page shown first (Tune: Everything opens the FLYWHEEL PIDF page). */
    int startPage;

    @Override public void runOpMode() {
        org.firstinspires.ftc.teamcode.robot.BulkReads.auto(hardwareMap);   // one bulk read per hub, refreshed automatically
        settings = MatchSettings.load();
        bench = ShooterCalibrationStorage.load();
        shots = MatchSettings.shots();
        boolean[] drive = DriveDirections.reversed();
        System.arraycopy(drive, 0, reversed, 0, 4);
        reversed[4] = DriveDirections.intakeReversed();
        reversed[5] = DriveDirections.transferReversed();
        for (int i = 0; i < 6; i++) {
            try { motors[i] = hardwareMap.get(DcMotor.class, MOTORS[i]); motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); direction(i); }
            catch (RuntimeException e) { missing.add(MOTORS[i]); }
        }
        try {
            flywheel = FlywheelPair.map(hardwareMap, "flywheel", FlywheelPair.SECOND_NAME);
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            gains(bench.p, bench.i, bench.f);
        } catch (RuntimeException e) { flywheel = null; missing.add("flywheel"); }
        hood = servo("hood");
        compression = servo("compression");
        turret = new MatchTurret(hardwareMap, settings, missing);
        odometry = new MatchOdometry(hardwareMap, settings, missing, false);
        loadShot();

        telemetry.addLine("Turret on its centre mark, robot still, then START. L1/R1 change page.");
        telemetry.addData("Missing", missing.isEmpty() ? "nothing" : missing.toString());
        telemetry.update();
        waitForStart();
        if (settings.turretDone && active()) powerTurret();
        page = Math.max(0, Math.min(PAGES.length - 1, startPage));

        double last = getRuntime();
        try {
            while (active()) {
                double t = getRuntime(), dt = Math.max(0.001, t - last);
                last = t;
                buttons();
                odometry.update(t);
                if (flywheel != null) {
                    double raw = flywheel.getVelocity() * 60 / ticks();
                    rpm += 0.35 * (raw - rpm);
                }
                if (press(0) || press(1)) {
                    page = (page + (press(1) ? 1 : PAGES.length - 1)) % PAGES.length;
                    pick = 0;
                    msg = "";
                    podStart = null;
                    stopMotors();
                }
                telemetry.addLine("=== " + PAGES[page] + " ===   (L1/R1: page)");
                switch (page) {
                    case 0: motorPage(); break;
                    case 1: pinpointPage(); break;
                    case 2: servoPage(); break;
                    case 3: pidfPage(t); break;
                    case 4: turretPage(dt); break;
                    case 5: shotPage(dt); break;
                    default: otherPage();
                }
                if (!msg.isEmpty()) telemetry.addLine(">> " + msg);
                if (!missing.isEmpty()) telemetry.addData("MISSING", missing);
                telemetry.addData("Loop", loopTimer.tickAndDescribe(t));
                telemetry.update();
            }
        } finally {
            stopMotors();
            turret.stop();
        }
    }

    // ---------------------------------------------------------------- 1
    private void motorPage() {
        if (press(6)) pick = (pick + MOTORS.length - 1) % MOTORS.length;
        if (press(7)) pick = (pick + 1) % MOTORS.length;
        if (press(4)) {
            if (pick < 6) {
                reversed[pick] = !reversed[pick];
                direction(pick);
                // Keep everything else the auto has saved in this file.
                Map<String, String> all = SimpleAutoStorage.load();
                for (int i = 0; i < 6; i++) all.put(KEYS[i], Boolean.toString(reversed[i]));
                msg = SimpleAutoStorage.save(all) ? MOTORS[pick] + " flipped and saved" : "SAVE FAILED: " + BringUpStorage.lastError();
            } else {
                settings.flywheelReversed = !settings.flywheelReversed;
                save("flywheel flipped and saved");
                if (flywheel != null) flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
            }
        }
        for (int i = 0; i < 6; i++) if (motors[i] != null) motors[i].setPower(g1().a && i == pick ? 0.3 : 0);
        if (flywheel != null) {
            mode(false);
            boolean full = g1().y && pick == 6 && rpm < MAX_RPM;
            boolean stopped = full && testDone && !Double.isNaN(testStart);
            flywheel.setPower(stopped ? 0 : full ? 1 : g1().a && pick == 6 ? 0.25 : 0);
            powerTest(full);
        }
        telemetry.addLine("ROBOT ON BLOCKS. D-pad up/down: motor. Hold Cross: spin it. Square: it went backwards, flip it.");
        telemetry.addData("Motor", MOTORS[pick]);
        telemetry.addLine(pick < 4 ? "Should roll the robot FORWARD" : pick == 4 ? "Should pull balls IN" : pick == 5 ? "Should move balls UP" : "Should throw balls OUT");
        if (pick == 6) {
            telemetry.addData("Speed (must be positive)", "%.0f rpm", rpm);
            telemetry.addLine("Slow? No ball, stand clear, hold Triangle until it stops (up to 20 s): full power test.");
        }
    }

    /**
     * Full power until the speed levels off (20 s at most), then says where the speed goes. A 6000 rpm goBILDA motor needs 12 V per 6000 rpm plus 1.3 V
     * per amp. If that adds up to the battery voltage, the motor is fine and something drags; if not, the wiring loses it.
     */
    private void powerTest(boolean full) {
        double t = getRuntime();
        if (!full) { testStart = Double.NaN; return; }
        if (Double.isNaN(testStart)) { testStart = t; testAmps = 0; testDone = false; testNext = t + 1; testLast = 0; msg = "Testing, keep holding Triangle"; }
        if (testDone) return;
        double amps = flywheel.first().getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS);
        testAmps += 0.2 * (amps - testAmps);
        double now = Math.abs(rpm), ran = t - testStart;
        boolean level = false;
        if (t >= testNext) {
            com.qualcomm.robotcore.util.RobotLog.ii("FlywheelCurve", String.format(Locale.US, "%.1f s  %.0f rpm  %.1f A", ran, now, testAmps));
            level = ran > 3 && now - testLast < 0.01 * now;   // gained under 1 % in the last second
            testLast = now;
            testNext = t + 1;
        }
        // Not turning: stop early so the motor does not cook.
        if (!(now < 100 ? ran > 1.5 : level || ran > 20)) return;
        testDone = true;
        double volts = flywheel.getBatteryVolts(), speed = Math.abs(rpm), lost = volts - speed * 12 / 6000 - testAmps * 1.3;
        String why = speed < 100 && testAmps > 2 ? "STUCK, or encoder not read"
                : testAmps < 0.1 ? "NO CURRENT: power cable or motor is disconnected"
                : lost > 2.5 ? "WIRING: bad cable, plug or extension"
                : speed < 4800 ? "DRAG: tight belt, rubbing, or a second motor braking it" : "GOOD";
        msg = String.format(java.util.Locale.US, "%s | %.0f rpm after %.0f s, %.1f A, %.1f V, %.1f V lost", why, speed, ran, testAmps, volts, lost);
        com.qualcomm.robotcore.util.RobotLog.ii("FlywheelTest", msg);
    }

    // ---------------------------------------------------------------- 2
    private void pinpointPage() {
        telemetry.addLine("Push by hand, do not turn the robot.");
        telemetry.addLine("1. Circle: zero (robot still).  2. Push FORWARD 2 ft, press Cross.  3. Circle again.  4. Push LEFT 2 ft, press Triangle.");
        double[] raw = odometry.raw();
        if (raw == null) { telemetry.addLine("No Pinpoint"); return; }
        if (press(3)) { odometry.recalibrate(); sleep(600); podStart = odometry.raw(); msg = "Zeroed. Push now."; }
        if ((press(2) || press(5)) && podStart == null) msg = "Press Circle first";
        else if (press(2) || press(5)) {
            double dx = raw[0] - podStart[0], dy = raw[1] - podStart[1];
            boolean forward = press(2), along = Math.abs(dx) > Math.abs(dy);   // the device's X moved most
            double big = along ? dx : dy, small = along ? dy : dx;
            if (Math.abs(big) < 8 || Math.abs(small) > 0.35 * Math.abs(big)) msg = "Not a clean push. Press Circle and try again.";
            else if (!forward && along != settings.podsSwapped) msg = "That does not match the forward push. Do FORWARD (Cross) again first.";
            else {
                if (forward) { settings.podsSwapped = !along; settings.odometryDone = false; }
                // Wanted: normal = forward +X, left +Y. Swapped = forward +Y, RIGHT +X.
                boolean wrong = forward || !settings.podsSwapped ? big < 0 : big > 0;
                if (wrong) { if (along) settings.xReversed = !settings.xReversed; else settings.yReversed = !settings.yReversed; }
                if (!forward) settings.odometryDone = true;
                odometry.applyDirections();
                podStart = null;
                save(forward ? "Forward saved (pods " + (settings.podsSwapped ? "SWAPPED, handled" : "normal") + "). Now Circle, push LEFT, Triangle." : "DONE. Both pods saved.");
            }
        }
        telemetry.addData("Position", "x %.1f  y %.1f in  heading %.1f deg (left must go up)", raw[0], raw[1], odometry.headingDeg());
        telemetry.addData("Finished", settings.odometryDone);
    }

    // ---------------------------------------------------------------- 3
    private void servoPage() {
        // Pollen-only: the "nectar" setting is still used as the OPEN position the plate sits at while balls load.
        String[] names = org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY ? new String[]{"OPEN compression (loading)", "POLLEN compression (shooting)", "HOOD"}
                : new String[]{"NECTAR compression", "POLLEN compression", "HOOD"};
        if (press(6)) pick = (pick + 2) % 3;
        if (press(7)) pick = (pick + 1) % 3;
        double step = (press(9) ? 1 : 0) - (press(8) ? 1 : 0);
        step *= g1().right_trigger > 0.3 ? 0.05 : 0.005;
        if (pick == 0) bench.nectarCompression = clip01(bench.nectarCompression + step);
        if (pick == 1) bench.pollenCompression = clip01(bench.pollenCompression + step);
        if (pick == 2) bench.hoodPosition = clip01(bench.hoodPosition + step);
        double value = pick == 0 ? bench.nectarCompression : pick == 1 ? bench.pollenCompression : bench.hoodPosition;
        Servo s = pick == 2 ? hood : compression;
        if (s != null && press(2)) { s.setPosition(value); enable(s); msg = "Powered, at " + fmt(value); }
        else if (s != null && step != 0 && enabled(s)) s.setPosition(value);
        if (press(3)) { for (Servo x : new Servo[]{hood, compression}) if (x instanceof PwmControl) ((PwmControl) x).setPwmDisable(); msg = "Limp: move them by hand"; }
        if (pick == 1 && press(5)) {
            // Crank geometry: pollen's squeeze is about 0.35 of the servo's travel from nectar's. Press again for the other side.
            double up = bench.nectarCompression + POLLEN_TRAVEL, down = bench.nectarCompression - POLLEN_TRAVEL;
            boolean goUp = up <= 1 && (down < 0 || Math.abs(bench.pollenCompression - up) > 0.001);
            bench.pollenCompression = clip01(goUp ? up : down);
            if (s != null) { s.setPosition(bench.pollenCompression); enable(s); }
            msg = "Guessed from nectar. Plate should move IN. If it did not, press Triangle again.";
        }
        if (press(4)) {
            settings.servosDone = true;
            msg = ShooterCalibrationStorage.save(bench) && settings.save() ? "SAVED all three" : "SAVE FAILED: " + BringUpStorage.lastError();
        }
        telemetry.addLine("D-pad up/down: which. Left/right: move (hold R2 = big steps). Cross: power it / go there. Circle: limp. Square: SAVE.");
        for (int i = 0; i < 3; i++)
            telemetry.addData((i == pick ? ">> " : "   ") + names[i], fmt(i == 0 ? bench.nectarCompression : i == 1 ? bench.pollenCompression : bench.hoodPosition));
        telemetry.addLine(pick == 0 && org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY ? "Hands clear, press Cross. Move until the plate is OPEN: a pollen ball rolls through without touching."
                : pick == 0 ? "Hands clear, press Cross. Nectar ball in: move until it is squeezed right."
                : pick == 1 ? "Press Triangle for a guess. Pollen ball in: move until it is squeezed right."
                : "Hands clear, press Cross. Move until the hood just rests on the backplate. Straining: press Circle.");
    }

    // ---------------------------------------------------------------- 4
    private void pidfPage(double t) {
        boolean running = tuner != null && tuner.running();
        boolean nectar = ball == BallType.NECTAR;
        if (!running) {
            if (press(5) && !org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY) ball = nectar ? BallType.POLLEN : BallType.NECTAR;
            double d = (press(6) ? 50 : 0) - (press(7) ? 50 : 0);
            if (nectar) bench.nectarRpm = rpmLimit(bench.nectarRpm + d); else bench.pollenRpm = rpmLimit(bench.pollenRpm + d);
            if (press(2)) {
                if (flywheel == null) msg = "No flywheel";
                else if (Math.abs(rpm) > 100) msg = "Wait for the flywheel to stop";
                else {
                    try {
                        tuner = new FlywheelAutoTuner(nectar ? bench.nectarRpm : bench.pollenRpm, ticks(), MAX_RPM);
                        FlywheelPair.RECOVERY_BOOST = false;
                        appliedI = Double.NaN;
                        tuner.start(t);
                        msg = "Running, about a minute. Keep clear. Circle stops it.";
                    } catch (IllegalArgumentException e) { tuner = null; msg = e.getMessage(); }
                }
            }
        } else {
            if (press(3)) tuner.abort("Circle pressed");
            if (flywheel.isOverCurrent()) tuner.abort("flywheel over-current");
            FlywheelAutoTuner.Output o = tuner.update(t, rpm, flywheel.getBatteryVolts());
            if (tuner.running()) {
                mode(o.velocityMode);
                if (o.velocityMode) {
                    if (o.i != appliedI) { flywheel.setPower(0); appliedI = o.i; }   // fresh integral for each trial
                    gains(o.p, o.i, o.f);
                    flywheel.setVelocity(o.targetRpm * ticks() / 60);
                } else flywheel.setPower(o.power);
            } else {
                flywheel.setPower(0);
                FlywheelPair.RECOVERY_BOOST = true;
                if (tuner.phase() == FlywheelAutoTuner.Phase.DONE) {
                    bench.p = tuner.resultP(); bench.i = tuner.resultI(); bench.d = 0; bench.f = tuner.resultF();
                    msg = (ShooterCalibrationStorage.save(bench) ? "SAVED. " : "SAVE FAILED. ") + tuner.message();
                } else msg = tuner.message();
                gains(bench.p, bench.i, bench.f);
            }
        }
        if (!running && press(4)) {
            settings.flywheelBatteryComp = !settings.flywheelBatteryComp;
            FlywheelPair.BATTERY_COMP = settings.flywheelBatteryComp;
            save("Flywheel battery compensation " + (settings.flywheelBatteryComp ? "ON" : "OFF") + ", saved");
        }
        telemetry.addLine(org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY ? "Cross: start the automatic PIDF tune (about a minute, keep clear). Circle: stop. D-pad up/down: pollen speed."
                : "Cross: start the automatic PIDF tune. Circle: stop. Triangle: ball. D-pad up/down: speed.");
        telemetry.addData("Square: battery compensation", "%s | %.1f V%s", FlywheelPair.BATTERY_COMP ? "ON" : "OFF",
                flywheel == null ? Double.NaN : flywheel.getBatteryVolts(), FlywheelPair.BATTERY_COMP ? "" : " (re-run the PIDF tune after changing it)");
        telemetry.addData("Ball / speed", "%s  %.0f rpm", ball, ball == BallType.NECTAR ? bench.nectarRpm : bench.pollenRpm);
        telemetry.addData("Flywheel", "%.0f rpm  %s", rpm, running ? tuner.phase() + " " + tuner.message() : "");
        telemetry.addData("P I F", "%.2f  %.2f  %.2f", bench.p, bench.i, bench.f);
    }

    // ---------------------------------------------------------------- 5
    private void turretPage(double dt) {
        MatchTurret.Waiter w = new MatchTurret.Waiter() { @Override public boolean sleep(long ms) { MatchTuningOpMode.this.sleep(ms); return active(); } };
        if (press(2)) { powerTurret(); msg = "Powered. The servo is at its middle: the turret must be on its mark."; }
        if (press(4)) {
            if (!turretOn) msg = "Press Cross first";
            else {
                telemetry.addLine("Calibrating, hands off...");
                telemetry.update();
                msg = turret.calibrate(w);
                turret.zero();
                if (settings.turretDone && msg.startsWith("SAVED")) { turret.showRight(w); msg += " Did the last move go RIGHT first? If it went LEFT press Circle."; }
            }
        }
        if (press(3)) { settings.cameraSign = -settings.cameraSign; settings.turretSign = -settings.turretSign; save("Left/right flipped and saved"); }
        if (press(5)) { settings.cameraSign = -settings.cameraSign; save("Follow direction flipped and saved. Hold L2 to check."); }
        if (press(6)) { settings.aimGain = Math.min(12, settings.aimGain + 0.5); save("Saved"); }
        if (press(7)) { settings.aimGain = Math.max(0.5, settings.aimGain - 0.5); save("Saved"); }
        turret.look(AllianceColor.UNKNOWN);
        // Hold D-pad left/right: power climbs slowly until the turret moves; a wiring and friction test, nothing is saved.
        int jog = now[9] ? 1 : now[8] ? -1 : 0;
        if (jog != 0 && !turretOn) msg = "Press Cross first";
        else if (jog != 0 && !turret.continuous()) msg = "Positional servo: use the left stick";
        else if (jog != 0 && !turret.rawAllowed()) msg = "Turret jog is off here without a measured angle (battery on the turret). Use Setup 4b to jog it.";
        else if (jog != 0) {
            jogSec += dt;
            jogPower = Math.min(0.6, 0.05 + 0.1 * jogSec);
            turret.raw(jogSec > 7 ? 0 : jog * jogPower);
            msg = String.format(Locale.US, "Power %.0f%%. Let go when it moves.%s", jogPower * 100, jogSec > 7 ? " NEVER MOVED? Wiring, servo power or a jam." : "");
        } else if (jogSec > 0) {
            turret.raw(0);
            jogSec = 0;
        } else if (turretOn) turret.move(stick() * 60, g1().left_trigger > 0.3, odometry.yawRateDeg(), 0, dt);
        // Robot turned by hand with the turret holding still: turning left must move the tag right. If not, left and right are swapped.
        boolean still = turretOn && settings.turretDone && stick() == 0 && g1().left_trigger <= 0.3 && jogSec == 0 && Double.isFinite(turret.txDeg);
        double yaw = odometry.headingDeg();
        if (!still || !Double.isFinite(yaw) || !Double.isFinite(checkTx) || turret.group() != checkGroup) { checkGroup = turret.group(); checkYaw = yaw; checkTx = turret.txDeg; }
        else if (Math.abs(yaw - checkYaw) > 10 && Math.abs(turret.txDeg - checkTx) > 5) {
            if ((yaw - checkYaw) * (turret.txDeg - checkTx) < 0) { turret.flipLeftRight(); save("Left and right were swapped: FIXED and saved"); }
            else msg = "Left and right are correct";
            checkYaw = yaw; checkTx = Double.NaN; checkGroup = -2;
        }
        telemetry.addLine("Turret on its mark, a HIVE tag 5 ft in front.");
        telemetry.addLine("Cross: power.  Square: CALIBRATE.  Hold L2: follow the tag.  Left stick: turn by hand.");
        telemetry.addLine("Will not move: hold D-pad left or right to test the servo.");
        telemetry.addLine("Turns AWAY from the tag: Triangle.  After calibrating, turn the robot by hand a little left: it checks itself.");
        telemetry.addLine("Too slow to follow: D-pad up. Shakes back and forth: D-pad down.");
        telemetry.addData("Turret", turret.describe());
        telemetry.addData("Servo type", turret.continuous() ? "continuous (angle is a guess)" : "positional (angle known)");
        telemetry.addData("Follow strength", "%.1f", settings.aimGain);
        telemetry.addData("Finished", settings.turretDone);
    }

    // ---------------------------------------------------------------- 6
    private void shotPage(double dt) {
        if (press(5) && !org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY) { ball = ball == BallType.POLLEN ? BallType.NECTAR : BallType.POLLEN; loadShot(); }
        if (press(2)) flywheelOn = !flywheelOn;
        if (press(3)) flywheelOn = false;
        if (press(6)) shotRpm = rpmLimit(shotRpm + 50);
        if (press(7)) shotRpm = rpmLimit(shotRpm - 50);
        if (press(8)) shotHood = clip01(shotHood - 0.01);
        if (press(9)) shotHood = clip01(shotHood + 0.01);
        turret.look(AllianceColor.UNKNOWN);
        if (turretOn) turret.move(stick() * 60, g1().left_trigger > 0.3, odometry.yawRateDeg(), 0, dt);
        if (settings.servosDone) {
            if (hood != null) { hood.setPosition(shotHood); enable(hood); }
            if (compression != null) { compression.setPosition(ball == BallType.NECTAR ? bench.nectarCompression : bench.pollenCompression); enable(compression); }
        }
        boolean ready = flywheelOn && Math.abs(Math.abs(rpm) - shotRpm) < 0.04 * shotRpm, feed = ready && g1().right_trigger > 0.3;
        if (flywheel != null) {
            mode(true);
            if (flywheelOn) flywheel.setVelocity(shotRpm * ticks() / 60); else flywheel.setPower(0);
        }
        if (motors[4] != null) motors[4].setPower(feed ? 1 : 0);
        if (motors[5] != null) motors[5].setPower(feed ? 1 : 0);
        if (press(4)) {
            if (!Double.isFinite(turret.rangeIn)) msg = "No tag in view, so no distance. Not saved.";
            else {
                shots.put(ball, turret.rangeIn, shotRpm, shotHood);
                msg = MatchSettings.saveShots(shots) ? String.format(Locale.US, "SAVED %s at %.0f in. Move to the next distance.", ball, turret.rangeIn) : "SAVE FAILED: " + BringUpStorage.lastError();
            }
        }
        if (press(10)) { shots.clear(ball); MatchSettings.saveShots(shots); msg = "Deleted all " + ball + " shots"; }
        if (!settings.servosDone) telemetry.addLine("DO PAGE 3 FIRST: hood and compression are limp.");
        telemetry.addLine("Left stick: turret.  Hold L2: aim at the tag.  Cross: flywheel.  R2: shoot.  D-pad up/down: speed, left/right: hood.  Square: that one scored, SAVE.");
        telemetry.addLine(org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY ? "Create: delete all pollen shots (start over)." : "Triangle: other ball.  Create: delete this ball's shots.");
        telemetry.addData("Ball / distance", "%s  %s", ball, Double.isFinite(turret.rangeIn) ? String.format(Locale.US, "%.0f in", turret.rangeIn) : "NO TAG");
        telemetry.addData("Flywheel", "%.0f / %.0f rpm%s", rpm, shotRpm, ready ? "  READY" : "");
        telemetry.addData("Hood", fmt(shotHood));
        telemetry.addData("Saved shots", "pollen %d, nectar %d (3 distances each is enough)", shots.size(BallType.POLLEN), shots.size(BallType.NECTAR));
    }

    private void loadShot() {
        double[] s = shots.at(ball, 60);
        shotRpm = s != null ? s[0] : ball == BallType.NECTAR ? bench.nectarRpm : bench.pollenRpm;
        shotHood = s != null ? s[1] : bench.hoodPosition;
    }

    // ---------------------------------------------------------------- 7
    private void otherPage() {
        if (pedro == null) pedro = org.firstinspires.ftc.teamcode.pedro.PedroSaved.missing();
        if (press(4)) {
            settings.manualBulkReads = !settings.manualBulkReads;
            save("BIOBUZZ Match hub reads: " + (settings.manualBulkReads ? "once per loop (MANUAL)" : "AUTO") + ", saved");
        }
        telemetry.addData("Square: BIOBUZZ Match hub reads", settings.manualBulkReads ? "once per loop (MANUAL, faster)" : "AUTO (the old way)");
        if (press(5)) {
            settings.cameraPoseResets = !settings.cameraPoseResets;
            save("Camera position resets " + (settings.cameraPoseResets ? "ON" : "OFF") + ", saved");
        }
        if (press(6) || press(7)) {
            double step = press(6) ? 5 : -5;
            settings.turretCapDeg = Math.max(org.firstinspires.ftc.teamcode.turret.TurretCap.MIN_DEG,
                    Math.min(org.firstinspires.ftc.teamcode.turret.TurretCap.MAX_DEG, settings.turretCapDeg + step));
            save(String.format(Locale.US, "Turret cap +-%.0f deg saved. Restart the OpMode you drive with to use it.", settings.turretCapDeg));
        }
        telemetry.addData("D-pad up/down: TURRET CAP", "+-%.0f deg each way%s", settings.turretCapDeg,
                settings.turretCapDeg > org.firstinspires.ftc.teamcode.turret.TurretCap.DEFAULT_DEG ? "  (WIDER than 100: is the battery off the turret?)" : "  (battery on the turret)");
        telemetry.addData("Triangle: camera position resets", settings.cameraPoseResets ? "ON (Pinpoint nudged back after a slip)" : "OFF (gap shown in Match, nothing moves)");
        telemetry.addLine("Ball colours: run \"Setup 2: Color Sensor Teach\" (3 minutes).");
        telemetry.addLine("Pedro (drives the auto): " + (pedro.isEmpty() ? "DONE" : pedro));
        telemetry.addLine("Laptop or phone on the robot Wi-Fi: http://192.168.43.1:10158");
    }

    // ---------------------------------------------------------------- helpers
    private void buttons() {
        System.arraycopy(now, 0, was, 0, now.length);
        boolean[] b = {g1().left_bumper, g1().right_bumper, g1().a, g1().b, g1().x, g1().y,
                g1().dpad_up, g1().dpad_down, g1().dpad_left, g1().dpad_right, g1().back};
        System.arraycopy(b, 0, now, 0, b.length);
    }

    /** 0 LB, 1 RB, 2 A, 3 B, 4 X, 5 Y, 6-9 D-pad up/down/left/right, 10 share. */
    private boolean press(int i) { return now[i] && !was[i]; }

    /** Squared: small pushes move the turret slowly. */
    private double stick() { double x = g1().left_stick_x; return Math.abs(x) < 0.08 ? 0 : x * Math.abs(x); }

    private void save(String ok) { msg = settings.save() ? ok : "SAVE FAILED: " + BringUpStorage.lastError(); }

    private void powerTurret() { turret.start(); turretOn = true; }

    private void direction(int i) { if (motors[i] != null) motors[i].setDirection(reversed[i] ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD); }

    private void mode(boolean velocity) {
        if (velocity == velocityMode) return;
        flywheel.setPower(0);
        flywheel.setMode(velocity ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        velocityMode = velocity;
    }

    private void gains(double p, double i, double f) { flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(p, i, 0, f)); }

    private void stopMotors() {
        flywheelOn = false;
        if (tuner != null && tuner.running()) { tuner.abort("left the page"); if (flywheel != null) gains(bench.p, bench.i, bench.f); }
        FlywheelPair.RECOVERY_BOOST = true;
        for (DcMotor m : motors) if (m != null) m.setPower(0);
        if (flywheel != null) flywheel.setPower(0);
    }

    private Servo servo(String name) {
        try {
            Servo s = hardwareMap.get(Servo.class, name);
            if (s instanceof PwmControl) { ((PwmControl) s).setPwmRange(MatchTurret.AXON); ((PwmControl) s).setPwmDisable(); }
            return s;
        } catch (RuntimeException e) { missing.add(name); return null; }
    }

    private static void enable(Servo s) { if (s instanceof PwmControl && !((PwmControl) s).isPwmEnabled()) ((PwmControl) s).setPwmEnable(); }
    private static boolean enabled(Servo s) { return !(s instanceof PwmControl) || ((PwmControl) s).isPwmEnabled(); }

    private double ticks() { return bench.ticksPerRev > 0 ? bench.ticksPerRev : 28; }
    private static double rpmLimit(double v) { return Math.max(500, Math.min(6000, v)); }
    private static double clip01(double v) { return Math.max(0, Math.min(1, v)); }
    private static String fmt(double v) { return String.format(Locale.US, "%.3f", v); }
}
