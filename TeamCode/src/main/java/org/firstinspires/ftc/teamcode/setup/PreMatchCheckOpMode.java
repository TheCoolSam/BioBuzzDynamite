package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.config.ConfigStore;
import org.firstinspires.ftc.teamcode.match.MatchSetup;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.robot.PreMatchCheck;
import org.firstinspires.ftc.teamcode.scoring.CompressionController;
import org.firstinspires.ftc.teamcode.scoring.ScoringSequencer;
import org.firstinspires.ftc.teamcode.turret.TurretSetup;
import org.firstinspires.ftc.teamcode.vision.hive.HiveCalibration;

import java.util.ArrayList;
import java.util.List;

/**
 * Pre-Match Check (Phase 3 R11): READ-ONLY. Nothing is powered or moved (the turret feedback is only read). Run it in
 * the queue; it takes a few seconds. READY / DEGRADED / UNSAFE with the exact fix for each item. D-pad scrolls.
 * The turret must be on its centre mark if its backend needs a confirm (Triangle, same as every OpMode's INIT).
 */
@TeleOp(name = "Pre-Match Check (read-only)", group = "Competition")
public final class PreMatchCheckOpMode extends LinearOpMode {
    private final boolean[] was = new boolean[4];

    @Override
    public void runOpMode() {
        org.firstinspires.ftc.teamcode.robot.BulkReads.auto(hardwareMap);   // one bulk read per hub, refreshed automatically
        MatchSettings settings = MatchSettings.load();
        MechanismProfiles mech = MechanismProfiles.load(settings);
        TurretSetup ts = MatchSettings.turretSetup();
        HiveCalibration hive = MatchSettings.hive();
        List<String> missing = new ArrayList<String>();
        TurretSystem turret = new TurretSystem(hardwareMap, ts, hive, missing);
        String[] drive = {PedroConstants.FRONT_LEFT_MOTOR, PedroConstants.BACK_LEFT_MOTOR, PedroConstants.FRONT_RIGHT_MOTOR, PedroConstants.BACK_RIGHT_MOTOR};
        for (String n : drive) need(DcMotor.class, n, missing);
        need(DcMotor.class, "flywheel", missing);
        need(DcMotor.class, mech.intake.deviceName, missing);
        need(DcMotor.class, mech.transfer.deviceName, missing);
        need(Servo.class, "hood", missing);
        need(Servo.class, "compression", missing);
        boolean feederMapped = hardwareMap.tryGet(DcMotor.class, mech.feeder.deviceName) != null || hardwareMap.tryGet(CRServo.class, mech.feeder.deviceName) != null;
        MatchOdometry odometry = new MatchOdometry(hardwareMap, settings, missing, true);
        Limelight3A ll = hardwareMap.tryGet(Limelight3A.class, "limelight");
        CompressionController.Calibration comp = CompressionController.Calibration.fromText(BringUpStorage.read(MatchSettings.COMPRESSION_FILE));
        ConfigStore store = BringUpStorage.store();
        int scroll = 0;
        String centre = "";

        while (!isStopRequested()) {
            double now = getRuntime();
            turret.initLoop(now);
            odometry.update(now);
            if (press(0, gamepad1.y)) centre = turret.confirmCentre(now);
            if (press(1, gamepad1.dpad_down)) scroll++;
            if (press(2, gamepad1.dpad_up)) scroll = Math.max(0, scroll - 1);

            PreMatchCheck.Facts f = new PreMatchCheck.Facts();
            f.missingHardware = missing;
            f.architecture = mech.revision == MechanismProfiles.REVISION && mech.intake.tuned ? mech.architecture.name() : "";
            f.feederNeeded = mech.architecture == ScoringSequencer.Architecture.DEDICATED_FEEDER;
            f.feederMapped = feederMapped;
            f.turretContinuous = ts.continuous();
            f.turretUsable = !ts.continuous() || ts.usable();
            f.turretProblem = ts.usable() ? turret.faultWhy() : ts.problems().toString();
            f.turretNeedsCentre = turret.needsCentreConfirm();
            f.turretFaulted = turret.faulted() && ts.usable();
            f.turretTravel = ts.travelDescribe();
            f.cameraConnected = ll != null && safeConnected(ll);
            f.cameraRunning = ll != null && safeRunning(ll);
            f.pipeline = ll == null ? -1 : pipeline(ll);
            f.visionProblems = hive.problems();
            f.visionCalibrated = f.visionProblems.isEmpty();
            f.allianceSet = MatchSetup.picked();
            f.odometryChecked = settings.odometryDone;
            f.odometryUsable = odometry.usable();
            f.batteryVolts = battery();
            for (ConfigStore.Entry e : ConfigStore.KNOWN) { f.configs.add(e); f.configStatus.add(store.status(e.file)); }
            f.competitionLocked = store.locked();
            f.pollenShots = BringUpStorage.shotPoints(BallType.POLLEN);
            f.nectarShots = BringUpStorage.shotPoints(BallType.NECTAR);
            f.hoodCalibrated = settings.servosDone;
            f.compressionVerified = comp.usable() && comp.verified;
            f.autos.add("Leave + Park");
            if (settings.odometryDone && missing.isEmpty()) f.autos.add("Preload + Park");
            if (BringUpStorage.read("biobuzz_pedro.txt") != null && settings.odometryDone) f.autos.add("Pedro paths");

            PreMatchCheck.Report r = PreMatchCheck.run(f);
            telemetry.addData("VERDICT", r.headline());
            if (!centre.isEmpty()) telemetry.addData("Centre", centre);
            telemetry.addLine("Read-only: nothing moves. D-pad up/down scrolls. Stop when done.");
            int shown = 0;
            // UNSAFE first, then DEGRADED, then OK.
            for (PreMatchCheck.Level l : new PreMatchCheck.Level[]{PreMatchCheck.Level.UNSAFE, PreMatchCheck.Level.DEGRADED, PreMatchCheck.Level.OK})
                for (PreMatchCheck.Item i : r.items) if (i.level == l) { if (shown++ >= scroll) telemetry.addLine(i.line()); }
            telemetry.update();
            if (isStarted() && !opModeIsActive()) break;
            sleep(50);
        }
        turret.stop();
    }

    private <T extends HardwareDevice> void need(Class<T> c, String name, List<String> missing) {
        if (hardwareMap.tryGet(c, name) == null) missing.add(name);
    }

    private static boolean safeConnected(Limelight3A ll) { try { return ll.isConnected(); } catch (RuntimeException e) { return false; } }

    private static boolean safeRunning(Limelight3A ll) { try { return ll.isRunning(); } catch (RuntimeException e) { return false; } }

    private static int pipeline(Limelight3A ll) { try { return ll.getStatus() == null ? -1 : ll.getStatus().getPipelineIndex(); } catch (RuntimeException e) { return -1; } }

    private double battery() {
        double v = Double.NaN;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            try { double x = s.getVoltage(); if (x > 0 && (Double.isNaN(v) || x < v)) v = x; } catch (RuntimeException ignored) { }
        }
        return v;
    }

    private boolean press(int i, boolean b) { boolean p = b && !was[i]; was[i] = b; return p; }
}
