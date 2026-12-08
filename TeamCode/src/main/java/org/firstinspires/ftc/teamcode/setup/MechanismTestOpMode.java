package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

/**
 * Setup 7: intake, transfer and the DC feeder, each tuned on its own and saved to {@link MechanismProfiles} (so a
 * motor swap is a re-tune here, not a code change). Flywheel stays off. Gamepad 1.
 *
 * <ul>
 *   <li>D-pad left/right: pick intake / transfer / feeder. D-pad up/down: its power (0.05 steps).</li>
 *   <li>Hold R1: run the picked one. Hold L2: run it backwards. Triangle: flip its direction (it must move balls
 *       TOWARDS the flywheel when R1 is held).</li>
 *   <li>Create + D-pad up/down: the motor installed (for the record: 312, 435, 1150...). Create + D-pad left/right:
 *       acceleration limit (0 = none).</li>
 *   <li>STALL: hold R1 with that mechanism deliberately blocked for a second, then Square: 80% of the peak current
 *       becomes its jam threshold. Create + Square clears it (current check off).</li>
 *   <li>Cross: ball-path run (intake + transfer until the ball sensor sees a ball, max 4 s).</li>
 *   <li>Circle with a ball staged: feeder release run (feeder until the sensor clears, max 2 s).</li>
 *   <li>Create + Triangle: ball path ARCHITECTURE (integrated transfer / dedicated feeder). Never switched by the
 *       match code. Circle's release run uses the transfer for INTEGRATED and the feeder for DEDICATED, and its
 *       measured stage-to-release time is kept (average of the runs).</li>
 *   <li>Create + Circle: one pre-spin isolation back-off pulse (watch: the preload must move AWAY from the wheel and
 *       stay in the robot); Create + Cross marks that back-off validated.</li>
 *   <li>Options saves all three (marks them tuned).</li>
 * </ul>
 */
@TeleOp(name = "Setup 7: Intake + Transfer + Feeder", group = "Setup")
public final class MechanismTestOpMode extends LinearOpMode {
    private static final double[] RPMS = {Double.NaN, 117, 223, 312, 435, 1150, 1620, 6000};
    private final boolean[] was = new boolean[20];

    @Override
    public void runOpMode() {
        MechanismProfiles mech = MechanismProfiles.load(MatchSettings.load());
        MechanismProfiles.Profile[] profiles = {mech.intake, mech.transfer, mech.feeder};
        DcMotor[] motors = new DcMotor[3];
        for (int i = 0; i < 3; i++) motors[i] = motor(profiles[i].deviceName);
        BallColorSensor color;
        try { color = new BallColorSensor(BringUpStorage.colors()); color.initialize(hardwareMap); } catch (RuntimeException e) { color = null; }
        while (!isStarted() && !isStopRequested()) {
            for (int i = 0; i < 3; i++) telemetry.addData(profiles[i].name + " \"" + profiles[i].deviceName + "\"", motors[i] == null ? "MISSING" : profiles[i].describe());
            telemetry.addData("Ball sensor", color == null ? "MISSING" : color.taught() ? "taught" : "NOT TAUGHT (Setup 2)");
            telemetry.update();
        }
        int sel = 0, releaseTimes = 0;
        double releaseSum = 0, backoffUntil = Double.NEGATIVE_INFINITY;
        double peak = 0, pathStart = Double.NaN, releaseStart = Double.NaN, prev = getRuntime();
        String msg = "";
        while (opModeIsActive()) {
            double now = getRuntime(), dt = Math.max(0.001, now - prev);
            prev = now;
            boolean create = gamepad1.back;
            if (press(0, gamepad1.dpad_right && !create)) { sel = (sel + 1) % 3; peak = 0; }
            if (press(1, gamepad1.dpad_left && !create)) { sel = (sel + 2) % 3; peak = 0; }
            MechanismProfiles.Profile p = profiles[sel];
            if (press(2, gamepad1.dpad_up && !create)) p.power = Math.min(1, p.power + 0.05);
            if (press(3, gamepad1.dpad_down && !create)) p.power = Math.max(0.1, p.power - 0.05);
            if (press(4, gamepad1.y)) p.reversed = !p.reversed;
            if (press(5, gamepad1.dpad_up && create)) p.motorRpm = RPMS[(indexOf(p.motorRpm) + 1) % RPMS.length];
            if (press(6, gamepad1.dpad_down && create)) p.motorRpm = RPMS[(indexOf(p.motorRpm) + RPMS.length - 1) % RPMS.length];
            if (press(7, gamepad1.dpad_right && create)) p.slewPerSec = Math.min(20, p.slewPerSec + 1);
            if (press(8, gamepad1.dpad_left && create)) p.slewPerSec = Math.max(0, p.slewPerSec - 1);

            boolean ball = false;
            if (color != null && color.taught()) { try { color.read(); ball = color.present(); } catch (RuntimeException ignored) { } }
            if (press(9, gamepad1.a && !create)) { pathStart = now; msg = "Ball-path run..."; }
            boolean dedicated = mech.architecture == org.firstinspires.ftc.teamcode.scoring.ScoringSequencer.Architecture.DEDICATED_FEEDER;
            if (press(14, gamepad1.y && create)) {
                mech.architecture = dedicated ? org.firstinspires.ftc.teamcode.scoring.ScoringSequencer.Architecture.INTEGRATED_TRANSFER
                        : org.firstinspires.ftc.teamcode.scoring.ScoringSequencer.Architecture.DEDICATED_FEEDER;
                dedicated = !dedicated;
                releaseTimes = 0; releaseSum = 0;
                msg = "Architecture: " + mech.architecture + " (Options to save)";
            }
            if (press(15, gamepad1.b && create)) { backoffUntil = now + mech.isolationBackoffSec; msg = String.format(Locale.US, "Back-off pulse %.2f s: did the preload move AWAY and stay in?", mech.isolationBackoffSec); }
            if (press(9, gamepad1.a && create)) { mech.isolationValidated = true; msg = "Pre-spin back-off marked VALIDATED (Options to save)"; }
            if (press(10, gamepad1.b && !create)) { if (ball) { releaseStart = now; msg = (dedicated ? "Feeder" : "Transfer") + " release run..."; } else msg = "No ball at the sensor to release"; }
            boolean path = Double.isFinite(pathStart), release = Double.isFinite(releaseStart);
            if (path && (ball || now - pathStart > 4)) {
                msg = ball ? String.format(Locale.US, "Ball reached the sensor in %.2f s", now - pathStart) : "NO BALL at the sensor after 4 s: stuck or not fed";
                pathStart = Double.NaN; path = false;
            }
            if (release && (!ball || now - releaseStart > 2)) {
                if (!ball) { releaseTimes++; releaseSum += now - releaseStart; mech.stageToReleaseSec = releaseSum / releaseTimes; }
                msg = !ball ? String.format(Locale.US, "Cleared the stage in %.2f s (average %.2f s over %d runs)", now - releaseStart, mech.stageToReleaseSec, releaseTimes)
                        : "BALL STILL AT THE SENSOR after 2 s: release mechanism too weak or jammed";
                releaseStart = Double.NaN; release = false;
            }

            double[] want = new double[3];
            if (gamepad1.right_bumper) want[sel] = 1;
            if (gamepad1.left_trigger > 0.3) want[sel] = -1;
            if (path) { want[0] = 1; want[1] = 1; }
            if (release) want[dedicated ? 2 : 1] = 1;
            if (now < backoffUntil) { want[1] = -1; if (!dedicated) want[0] = 0; }
            for (int i = 0; i < 3; i++) if (motors[i] != null) motors[i].setPower(profiles[i].output(want[i], dt));

            double amps = amps(motors[sel]);
            if (want[sel] > 0 && Double.isFinite(amps)) peak = Math.max(peak, amps); else if (want[sel] == 0) peak = 0;
            if (press(11, gamepad1.x && !create)) {
                if (peak < 0.5) msg = "No load seen: hold R1 with it blocked first";
                else { p.stallAmps = 0.8 * peak; msg = String.format(Locale.US, "%s jam threshold %.1f A (80%% of %.1f A peak)", p.name, p.stallAmps, peak); }
            }
            if (press(12, gamepad1.x && create)) { p.stallAmps = Double.NaN; msg = p.name + " jam threshold cleared (current check off)"; }
            if (press(16, gamepad1.left_bumper && create)) { mech.cycleBurst(); msg = "Burst cadence " + mech.describeBurst() + " (Options to save)"; }
            if (press(13, gamepad1.options)) {
                for (MechanismProfiles.Profile q : profiles) q.tuned = true;
                msg = mech.save() ? "SAVED (all three marked tuned)" : "SAVE FAILED: " + BringUpStorage.lastError();
            }

            for (int i = 0; i < 3; i++)
                telemetry.addData((i == sel ? "> " : "  ") + profiles[i].name, motors[i] == null ? "MISSING \"" + profiles[i].deviceName + "\"" : profiles[i].describe()
                        + (profiles[i].slewPerSec > 0 ? String.format(Locale.US, ", accel limit %.0f/s", profiles[i].slewPerSec) : ""));
            telemetry.addData("Current", "%s | peak %.1f A", Double.isFinite(amps) ? String.format(Locale.US, "%.1f A", amps) : "no reading", peak);
            telemetry.addData("Ball at sensor", ball);
            telemetry.addData("Architecture (Create+Triangle)", mech.describeArchitecture(motors[2] != null));
            telemetry.addData("Burst (Create+L1)", mech.describeBurst());
            telemetry.addLine("D-pad L/R pick | up/down power | R1 run | L2 back | Triangle flip | Square stall | Cross path | Circle release | Options save");
            if (!msg.isEmpty()) telemetry.addLine(">> " + msg);
            telemetry.update();
        }
        for (DcMotor m : motors) if (m != null) m.setPower(0);
    }

    private static int indexOf(double rpm) {
        for (int i = 1; i < RPMS.length; i++) if (RPMS[i] == rpm) return i;
        return 0;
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

    private static double amps(DcMotor m) {
        if (!(m instanceof DcMotorEx)) return Double.NaN;
        try { return ((DcMotorEx) m).getCurrent(CurrentUnit.AMPS); } catch (RuntimeException e) { return Double.NaN; }
    }

    private boolean press(int i, boolean now) { boolean p = now && !was[i]; was[i] = now; return p; }
}
