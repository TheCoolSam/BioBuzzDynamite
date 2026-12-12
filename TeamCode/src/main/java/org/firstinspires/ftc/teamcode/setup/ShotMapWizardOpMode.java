package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.robot.FlywheelPair;
import org.firstinspires.ftc.teamcode.scoring.BallColorClassifier;
import org.firstinspires.ftc.teamcode.scoring.LauncherSetup;
import org.firstinspires.ftc.teamcode.scoring.ShooterCalibrationStorage;
import org.firstinspires.ftc.teamcode.scoring.ShotDetector;
import org.firstinspires.ftc.teamcode.scoring.ShotMapSearch;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Shot Map Wizard (about 25 minutes for both balls). Writes the shot table the competition TeleOp uses.
 *
 * <p>Before: Setup 2 (colour teach) and the Shooter Bench Tuner (flywheel PIDF, pollen/nectar RPM and
 * compression, SAVE_CALIBRATION). Turret pointed straight ahead, robot aimed at the HIVE by hand.
 *
 * <p><b>Step 1, hood and compression stops</b> (once, or press BACK to redo):
 * D-pad up/down jogs the hood. Rest it on its fully-UP stop (0 deg), press A; then on its fully-DOWN stop
 * (-55 deg), press A. D-pad left/right jogs compression: fully CLOSED, press A; fully OPEN, press A.
 *
 * <p><b>Step 2, shots</b>, for each ball and 3-4 distances (tape-measure from the turret centre to the
 * HIVE, e.g. 36, 60, 84, 108 in):
 * <ul>
 *   <li>D-pad left/right: distance -/+ 6 in. Y: switch ball (it also follows the colour sensor).</li>
 *   <li>LB: load one ball to the feeder. RT: fire (waits for flywheel speed).</li>
 *   <li>After each shot: D-pad UP = went over / too high, D-pad DOWN = short / too low, A = SCORED.
 *       The wizard moves the hood and you shoot again. A saves this distance.</li>
 *   <li>Bumpers (right / left stick button): RPM +/-100 for this distance if the hood alone cannot reach.</li>
 *   <li>X: re-save files now. BACK: redo step 1.</li>
 * </ul>
 * The release delay is measured from every shot's flywheel dip; flight time is estimated (25 %).
 */
// Hidden from the Driver Hub list (Dec 2026, easier tuning): shots are tuned in Setup 8 (Tune: Everything step 8). Delete this line to show it again.
@com.qualcomm.robotcore.eventloop.opmode.Disabled
@TeleOp(name = "Setup 3: Shot Map Wizard", group = "Setup")
public final class ShotMapWizardOpMode extends LinearOpMode {
    private static final double WHEEL_DIAMETER_IN = 72.0 / 25.4, SLIP = 0.5;
    private static final double TARGET_HEIGHT_IN = 35.0, HEIGHT_TOL_IN = 2.0;
    private static final double SETTLE_SEC = 0.25, RPM_TOL = 80, RPM_STABLE_SEC = 0.10;
    private static final double TICKS_PER_REV_DEFAULT = 28.0;
    private static final double JOG_RATE = 0.25, FEED_SEC = 0.5, LOAD_TIMEOUT_SEC = 3.0;

    private Servo hood, compression;
    private CRServo feeder;
    private DcMotor intake, transfer;
    private FlywheelPair flywheel;
    private BallColorSensor color;
    private ShooterCalibrationStorage.Data bench;

    @Override
    public void runOpMode() {
        org.firstinspires.ftc.teamcode.robot.BulkReads.auto(hardwareMap);   // one bulk read per hub, refreshed automatically
        bench = ShooterCalibrationStorage.load();
        StringBuilder missing = new StringBuilder();
        try {
            hood = hardwareMap.get(Servo.class, "hood");
            compression = hardwareMap.get(Servo.class, "compression");
            for (Servo s : new Servo[]{hood, compression})
                if (s instanceof PwmControl) ((PwmControl) s).setPwmRange(new PwmControl.PwmRange(500, 2500, 20000));
            try { feeder = hardwareMap.get(CRServo.class, "feeder"); } catch (RuntimeException noFeeder) { feeder = null; }
            intake = hardwareMap.get(DcMotor.class, "intake");
            transfer = hardwareMap.get(DcMotor.class, "transfer");
            flywheel = FlywheelPair.map(hardwareMap, "flywheel", FlywheelPair.SECOND_NAME);
            flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(bench.p, bench.i, bench.d, bench.f));
        } catch (RuntimeException e) { missing.append(e.getMessage()); }
        try { color = new BallColorSensor(BringUpStorage.colors()); color.initialize(hardwareMap); } catch (RuntimeException e) { color = null; }

        LauncherSetup setup = BringUpStorage.launcher();
        telemetry.addLine(missing.length() > 0 ? "MISSING HARDWARE: " + missing : "Ready.");
        telemetry.addLine(setup == null ? "Step 1 (hood/compression stops) runs first." : "Stops already measured. BACK redoes them.");
        telemetry.addLine(color == null || !color.taught() ? "Colour sensor not taught: switch balls with Y." : "Colour sensor ready.");
        if (feeder == null) telemetry.addLine("No feeder: RT runs the transfer until the ball fires.");
        telemetry.update();
        waitForStart();
        if (missing.length() > 0) return;

        if (setup == null) setup = measureStops();
        if (setup == null) return;

        List<ShotMapSearch.Point> pollen = ShotMapSearch.parse(BringUpStorage.shots(BallType.POLLEN));
        List<ShotMapSearch.Point> nectar = ShotMapSearch.parse(BringUpStorage.shots(BallType.NECTAR));
        BallType ball = BallType.POLLEN;
        double range = 36;
        double[] rpmTrim = {0, 0};
        ShotMapSearch search = new ShotMapSearch(startPitch(pollen, range));
        ShotDetector detector = ShotDetector.defaults();
        double ticksPerRev = bench.ticksPerRev > 0 ? bench.ticksPerRev : TICKS_PER_REV_DEFAULT;
        String msg = "Set the distance (D-pad L/R), LB load, RT fire.";
        boolean waitingCall = false;
        double feedUntil = -1, loadUntil = -1, ballSeenAt = -1;
        Edge up = new Edge(), down = new Edge(), left = new Edge(), right = new Edge(), a = new Edge(), y = new Edge(), x = new Edge(),
                rb = new Edge(), lb = new Edge(), rt = new Edge(), back = new Edge(), lsb = new Edge();

        while (opModeIsActive()) {
            double now = getRuntime();
            List<ShotMapSearch.Point> points = ball == BallType.POLLEN ? pollen : nectar;
            int bi = ball == BallType.POLLEN ? 0 : 1;
            double baseRpm = ball == BallType.POLLEN ? bench.pollenRpm : bench.nectarRpm;
            double rpm = Math.max(500, baseRpm + rpmTrim[bi]);
            double compServo = ball == BallType.POLLEN ? bench.pollenCompression : bench.nectarCompression;
            double gap = setup.gapMmForServo(compServo);

            // colour sensor follows the ball automatically
            if (color != null && color.taught()) {
                color.read();
                BallType seen = color.classify();
                if (seen != null && seen != ball && !waitingCall) {
                    ball = seen; search.reset(startPitch(ball == BallType.POLLEN ? pollen : nectar, range));
                    msg = "Colour sensor: " + ball + " loaded.";
                }
            }

            if (back.press(gamepad1.back)) { LauncherSetup s = measureStops(); if (s != null) setup = s; continue; }
            if (y.press(gamepad1.y) && !org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY) { ball = ball == BallType.POLLEN ? BallType.NECTAR : BallType.POLLEN; search.reset(startPitch(ball == BallType.POLLEN ? pollen : nectar, range)); waitingCall = false; msg = "Ball: " + ball; continue; }
            if (left.press(gamepad1.dpad_left) && !waitingCall) { range = Math.max(12, range - 6); search.reset(startPitch(points, range)); }
            if (right.press(gamepad1.dpad_right) && !waitingCall) { range = Math.min(180, range + 6); search.reset(startPitch(points, range)); }
            if (rb.press(gamepad1.right_bumper)) rpmTrim[bi] += 100;
            if (lsb.press(gamepad1.left_stick_button)) rpmTrim[bi] -= 100;

            // load one ball
            if (lb.press(gamepad1.left_bumper)) { loadUntil = now + LOAD_TIMEOUT_SEC; ballSeenAt = -1; msg = "Loading..."; }
            boolean loading = now < loadUntil;
            if (loading && color != null && color.taught() && color.present()) {
                if (ballSeenAt < 0) ballSeenAt = now;
                // No feeder: stop right at the sensor, or the transfer would push it into the flywheel.
                if (feeder == null || now - ballSeenAt > 0.25) { loadUntil = -1; loading = false; msg = "Loaded. RT to fire."; }
            }

            // fire
            double actualRpm = flywheel.getVelocity() * 60 / ticksPerRev;
            boolean atSpeed = Math.abs(actualRpm - rpm) <= 0.03 * rpm;
            if (rt.press(gamepad1.right_trigger > 0.5) && !waitingCall) {
                if (atSpeed) { feedUntil = now + FEED_SEC; msg = "Fired. Call it: UP high, DOWN low, A scored."; waitingCall = true; }
                else msg = String.format(Locale.US, "Flywheel not at speed yet (%.0f / %.0f rpm)", actualRpm, rpm);
            }
            boolean feeding = now < feedUntil;
            if (feeder != null) feeder.setPower(feeding ? 0.8 : 0);
            detector.update(now, feeding, actualRpm, rpm);
            if (detector.exit()) {
                search.recordReleaseDelay(detector.lastReleaseDelaySec());
                if (feeder == null) feedUntil = -1;   // the ball is out: stop the transfer before it sends the next one
            }
            // Without a feeder the transfer (and intake behind it) does the firing push.
            boolean pushing = loading || (feeder == null && feeding);
            intake.setPower(pushing ? 0.6 : 0);
            transfer.setPower(pushing ? 0.6 : 0);

            // the call
            if (waitingCall && !feeding) {
                if (up.press(gamepad1.dpad_up)) { search.call(ShotMapSearch.Call.HIGH); waitingCall = false; msg = String.format(Locale.US, "Too high: hood to %.1f deg. LB, RT.", search.pitchDeg()); }
                else if (down.press(gamepad1.dpad_down)) { search.call(ShotMapSearch.Call.LOW); waitingCall = false; msg = String.format(Locale.US, "Too low: hood to %.1f deg. LB, RT.", search.pitchDeg()); }
                else if (a.press(gamepad1.a)) {
                    ShotMapSearch.addOrReplace(points, search.accept(range, rpm, gap));
                    waitingCall = false;
                    boolean ok = save(pollen, nectar);
                    msg = String.format(Locale.US, "SAVED %s at %.0f in (%s). Next distance: D-pad right.", ball, range, ok ? "files written" : "WRITE FAILED");
                }
            } else { up.press(gamepad1.dpad_up); down.press(gamepad1.dpad_down); a.press(gamepad1.a); }
            if (x.press(gamepad1.x)) msg = save(pollen, nectar) ? "Files saved." : "Saving FAILED (see log).";

            hood.setPosition(setup.pitchServo().map(Math.toRadians(search.pitchDeg())));
            compression.setPosition(compServo);
            flywheel.setVelocity(rpm * ticksPerRev / 60);

            telemetry.addLine(msg);
            telemetry.addData("Ball / distance", "%s  %.0f in", ball, range);
            telemetry.addData("Flywheel", "%.0f / %.0f rpm%s", actualRpm, rpm, atSpeed ? "  READY" : "");
            telemetry.addData("Hood", "%.1f deg (%s)", search.pitchDeg(), search.bracketed() ? "narrowing" : "searching");
            telemetry.addData("Compression", "servo %.3f = gap %.1f mm", compServo, gap);
            telemetry.addData("Release delays", "%s", search.releaseDelays());
            telemetry.addData("Saved " + ball, "%d distances (need 2+; 3-4 best)", points.size());
            for (ShotMapSearch.Point p : points)
                telemetry.addLine(String.format(Locale.US, "   %.0f in: %.0f rpm, hood %.1f deg", p.rangeInches, p.rpm, p.pitchDeg));
            telemetry.addLine("L/R distance | Y ball | LB load | RT fire | UP high | DOWN low | A scored | RB/LSB rpm | X save");
            telemetry.update();
        }
        flywheel.setPower(0);
        if (feeder != null) feeder.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
    }

    /** Start each distance from the pitch the saved points suggest (linear between neighbours). */
    private static double startPitch(List<ShotMapSearch.Point> pts, double range) {
        if (pts.isEmpty()) return -25.0;
        ShotMapSearch.Point lo = null, hi = null;
        for (ShotMapSearch.Point p : pts) {
            if (p.rangeInches <= range && (lo == null || p.rangeInches > lo.rangeInches)) lo = p;
            if (p.rangeInches >= range && (hi == null || p.rangeInches < hi.rangeInches)) hi = p;
        }
        if (lo == null) return hi.pitchDeg;
        if (hi == null || hi == lo) return lo.pitchDeg;
        return lo.pitchDeg + (hi.pitchDeg - lo.pitchDeg) * (range - lo.rangeInches) / (hi.rangeInches - lo.rangeInches);
    }

    private boolean save(List<ShotMapSearch.Point> pollen, List<ShotMapSearch.Point> nectar) {
        boolean ok = true;
        if (!pollen.isEmpty()) ok &= BringUpStorage.write(BringUpStorage.POLLEN_SHOTS,
                ShotMapSearch.csv(pollen, WHEEL_DIAMETER_IN, SLIP, TARGET_HEIGHT_IN, HEIGHT_TOL_IN, SETTLE_SEC, RPM_TOL, RPM_STABLE_SEC));
        if (!nectar.isEmpty()) ok &= BringUpStorage.write(BringUpStorage.NECTAR_SHOTS,
                ShotMapSearch.csv(nectar, WHEEL_DIAMETER_IN, SLIP, TARGET_HEIGHT_IN, HEIGHT_TOL_IN, SETTLE_SEC, RPM_TOL, RPM_STABLE_SEC));
        return ok;
    }

    /** Step 1: jog to each stop and press A. Returns null if stopped. */
    private LauncherSetup measureStops() {
        String[] prompts = {"Jog the HOOD (D-pad up/down) onto its fully-UP stop (0 deg), then A",
                "Jog the HOOD onto its fully-DOWN stop (-55 deg), then A",
                "Jog COMPRESSION (D-pad left/right) fully CLOSED, then A",
                "Jog COMPRESSION fully OPEN, then A"};
        double[] got = new double[4];
        double h = 0.5, c = bench.pollenCompression;
        Edge a = new Edge();
        double last = getRuntime();
        for (int step = 0; step < 4 && opModeIsActive(); ) {
            double now = getRuntime(), dt = Math.min(0.1, now - last);
            last = now;
            if (gamepad1.dpad_up) h = Math.min(1, h + JOG_RATE * dt);
            if (gamepad1.dpad_down) h = Math.max(0, h - JOG_RATE * dt);
            if (gamepad1.dpad_right) c = Math.min(1, c + JOG_RATE * dt);
            if (gamepad1.dpad_left) c = Math.max(0, c - JOG_RATE * dt);
            hood.setPosition(h);
            compression.setPosition(c);
            if (a.press(gamepad1.a)) { got[step] = step < 2 ? h : c; step++; }
            telemetry.addLine("STEP 1: hood and compression stops (" + Math.min(step + 1, 4) + "/4)");
            telemetry.addLine(step < 4 ? prompts[step] : "");
            telemetry.addData("Hood servo", "%.3f", h);
            telemetry.addData("Compression servo", "%.3f", c);
            telemetry.addLine("Stop just before the servo strains (back off a hair from the hard stop).");
            telemetry.update();
        }
        if (!opModeIsActive()) return null;
        try {
            LauncherSetup s = new LauncherSetup(got[0], got[1], got[2], got[3]);
            BringUpStorage.write(BringUpStorage.LAUNCHER, s.toText());
            return s;
        } catch (IllegalArgumentException e) {
            telemetry.addLine("Not saved: " + e.getMessage() + " Restarting step 1.");
            telemetry.update();
            sleep(2500);
            return measureStops();
        }
    }

    /** Rising-edge detector for a button. */
    private static final class Edge {
        private boolean was;
        boolean press(boolean now) { boolean p = now && !was; was = now; return p; }
    }
}
