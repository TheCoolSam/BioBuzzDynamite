package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.config.ConfigStore;
import org.firstinspires.ftc.teamcode.robot.PreMatchCheck;
import org.firstinspires.ftc.teamcode.vision.hive.HiveCalibration;
import org.firstinspires.ftc.teamcode.vision.hive.HiveTagMap;
import org.firstinspires.ftc.teamcode.vision.hive.VisionValidation;

import java.util.ArrayList;
import java.util.List;

/** Phase 3 R11: Setup 6 validation maths and the read-only pre-match verdict. */
public final class Phase3CalibrationScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    public static void main(String[] args) {
        mirror();
        normalAxis();
        latency();
        preMatch();
        System.out.println("PHASE 3 CALIBRATION CHECKS PASSED (" + passed + ")");
    }

    static void mirror() {
        HiveCalibration c = new HiveCalibration();
        check(!VisionValidation.mirrorCheck(c, HiveTagMap.Cell.BLUE_FAR, -50, -5).isEmpty(), "Mirror: RED not taught -> refused");
        c.tiltUpDeg[HiveTagMap.Cell.RED_FAR.ordinal()] = -55; c.tiltDownDeg[HiveTagMap.Cell.RED_FAR.ordinal()] = -5;
        check(VisionValidation.mirrorCheck(c, HiveTagMap.Cell.BLUE_FAR, -53, -6).isEmpty(), "Mirror: BLUE matches the mirrored RED -> valid");
        check(VisionValidation.mirrorCheck(c, HiveTagMap.Cell.BLUE_FAR, -40, -6).contains("teach BLUE"), "Mirror: BLUE differs -> teach separately");
        check(!VisionValidation.mirrorCheck(c, HiveTagMap.Cell.BLUE_FAR, -53, Double.NaN).isEmpty(), "Mirror: both states needed");
    }

    /** Tags on a plane facing the camera (normal -Z in camera space) with orientation such that the tag's +Z is the normal. */
    static void normalAxis() {
        VisionValidation.NormalAxisFinder f = new VisionValidation.NormalAxisFinder();
        for (int k = 0; k < 70; k++) {
            double yaw = -20 + k * 0.5;   // cluster turned about the camera's vertical axis
            // normalFromYpr uses R = Rz(yaw) Ry(pitch) Rx(roll): pitch rotates about Y. Use pitch = yaw here.
            double[] axisZ = org.firstinspires.ftc.teamcode.vision.hive.TagObservation.normalFromYpr(0, yaw, 0, "+Z");
            List<double[]> pos = new ArrayList<double[]>(), ypr = new ArrayList<double[]>();
            double[][] grid = {{-2.5, -2.5}, {2.5, -2.5}, {-2.5, 2.5}, {2.5, 2.5}};
            // In-plane axes perpendicular to axisZ: u = Y, v = axisZ x Y.
            double[] u = {0, 1, 0}, v = {axisZ[1] * u[2] - axisZ[2] * u[1], axisZ[2] * u[0] - axisZ[0] * u[2], axisZ[0] * u[1] - axisZ[1] * u[0]};
            for (double[] g : grid) {
                pos.add(new double[]{g[0] * u[0] + g[1] * v[0], 60 + g[0] * u[1] + g[1] * v[1], 60 + g[0] * u[2] + g[1] * v[2]});
                ypr.add(new double[]{0, yaw, 0});
            }
            f.add(pos, ypr);
        }
        check(f.frames() == 70, "Normal axis: frames counted");
        String axis = f.accepted(60, 4);
        check(axis.equals("+Z") || axis.equals("-Z"), "Normal axis: the face-normal axis is found (" + axis + ", err " + f.meanErrorDeg(f.bestIndex()) + ")");
        check(new VisionValidation.NormalAxisFinder().accepted(60, 4).isEmpty(), "Normal axis: no data -> nothing accepted");
    }

    static void latency() {
        VisionValidation.LatencyFinder l = new VisionValidation.LatencyFinder();
        double trueExtra = 0.045, tagBearing = 12;
        for (int i = 0; i < 300; i++) {
            double t = i * 0.01;
            double th = 15 * Math.sin(2 * Math.PI * t / 1.2);
            l.turret(t, th);
            if (i % 3 == 0 && t > 0.2) {
                double realCapture = t - 0.03;                       // what the camera really saw
                double thAt = 15 * Math.sin(2 * Math.PI * realCapture / 1.2);
                double estCapture = realCapture + trueExtra;         // our estimate misses the extra latency
                l.camera(estCapture, tagBearing - thAt);
            }
        }
        double e = l.bestExtraSec(-0.05, 0.15, 0.002);
        check(Math.abs(e - trueExtra) <= 0.004, "Latency: synchronized motion recovers the hidden latency (" + e + ")");
        VisionValidation.LatencyFinder still = new VisionValidation.LatencyFinder();
        for (int i = 0; i < 100; i++) { still.turret(i * 0.01, 0); still.camera(i * 0.01, 5); }
        check(Double.isNaN(still.bestExtraSec(-0.05, 0.15, 0.002)), "Latency: no turret motion -> no answer (never invented)");
    }

    static PreMatchCheck.Facts good() {
        PreMatchCheck.Facts f = new PreMatchCheck.Facts();
        f.architecture = "INTEGRATED_TRANSFER"; f.turretContinuous = true; f.turretUsable = true; f.turretTravel = "+-120";
        f.cameraConnected = true; f.cameraRunning = true; f.pipeline = 0; f.visionCalibrated = true; f.allianceSet = true;
        f.odometryChecked = true; f.odometryUsable = true; f.batteryVolts = 13.2;
        for (ConfigStore.Entry e : ConfigStore.KNOWN) { f.configs.add(e); f.configStatus.add(ConfigStore.Status.OK); }
        f.competitionLocked = true; f.pollenShots = 6; f.nectarShots = 6; f.hoodCalibrated = true; f.compressionVerified = true;
        f.autos.add("Leave + Park");
        return f;
    }

    static void preMatch() {
        PreMatchCheck.Report r = PreMatchCheck.run(good());
        check(r.overall == PreMatchCheck.Level.OK, "Pre-match: everything good -> READY (" + r.headline() + ")");
        PreMatchCheck.Facts f = good(); f.allianceSet = false;
        check(PreMatchCheck.run(f).overall == PreMatchCheck.Level.UNSAFE, "Pre-match: no alliance -> UNSAFE");
        f = good(); f.feederNeeded = true; f.feederMapped = false;
        r = PreMatchCheck.run(f);
        check(r.overall == PreMatchCheck.Level.UNSAFE && r.items.get(1).fix.contains("Setup 7"), "Pre-match: dedicated feeder missing -> UNSAFE with the fix");
        f = good(); f.batteryVolts = 12.5;
        check(PreMatchCheck.run(f).overall == PreMatchCheck.Level.DEGRADED, "Pre-match: tired battery -> DEGRADED");
        f = good(); f.batteryVolts = 11.9;
        check(PreMatchCheck.run(f).overall == PreMatchCheck.Level.UNSAFE, "Pre-match: flat battery -> UNSAFE");
        f = good(); f.configStatus.set(4, ConfigStore.Status.STALE);
        check(PreMatchCheck.run(f).overall == PreMatchCheck.Level.UNSAFE, "Pre-match: required calibration stale after a hardware change -> UNSAFE");
        f = good(); f.configStatus.set(11, ConfigStore.Status.MISSING);
        check(PreMatchCheck.run(f).overall == PreMatchCheck.Level.OK, "Pre-match: optional file missing is fine");
        f = good(); f.turretNeedsCentre = true;
        check(PreMatchCheck.run(f).overall == PreMatchCheck.Level.UNSAFE, "Pre-match: turret centre not confirmed -> UNSAFE");
        f = good(); f.cameraConnected = false;
        check(PreMatchCheck.run(f).overall == PreMatchCheck.Level.DEGRADED, "Pre-match: no camera -> DEGRADED (manual aim)");
        f = good(); f.pipeline = 3;
        check(PreMatchCheck.run(f).overall == PreMatchCheck.Level.UNSAFE, "Pre-match: wrong pipeline -> UNSAFE");
        f = good(); f.turretContinuous = false;
        check(PreMatchCheck.run(f).overall == PreMatchCheck.Level.DEGRADED, "Pre-match: positional turret -> DEGRADED (not +-120)");
    }
}
