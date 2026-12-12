package org.firstinspires.ftc.teamcode.setup;

import org.firstinspires.ftc.teamcode.turret.TurretSetup;
import org.firstinspires.ftc.teamcode.vision.hive.HiveCalibration;

import org.firstinspires.ftc.teamcode.scoring.CompressionController;
import org.firstinspires.ftc.teamcode.scoring.ShooterCalibrationStorage;
import org.firstinspires.ftc.teamcode.scoring.ShotTable;

import java.io.IOException;
import java.io.StringReader;
import java.util.Properties;

/** Everything "BIOBUZZ Tuning" measures that the TeleOp and the auto use. Saved on the Control Hub. */
public final class MatchSettings {
    private static final String FILE = "biobuzz_match.txt", SHOTS = "biobuzz_match_shots.txt";

    /** Servo direction that turns the turret right; camera sign (-1: image is upside down). */
    public int turretSign = 1, cameraSign = -1;
    /** Positional pinion: turret degrees for the servo's whole 0..1 travel. Axon 355 deg / 2.5. */
    public double turretSpanDeg = 142;
    /** Continuous pinion: turret degrees per second at full power. */
    public double turretDegPerSec = 210;
    /** Continuous pinion: power that only just gets the turret moving. */
    public double turretMinPower;
    /** How hard the turret chases the tag: degrees per second for each degree off. */
    public double aimGain = 4;
    /** Moving shots: 0 = off, 1 = normal. */
    public double leadScale = 1;
    /** Pinpoint pods plugged into each other's ports, and their directions. */
    public boolean podsSwapped, xReversed, yReversed;
    /** From Pedro's Pinpoint Tuner: pod offsets in inches, and the pod type. */
    public double podX, podY;
    public boolean swingArmPods, pinpointTuned;
    public boolean flywheelReversed;
    /**
     * Limelight on the turret, measured in "Vision Calibration": how far the camera points LEFT of the turret axis,
     * its upward pitch (NaN = not measured: no up/down CELL detection, no field model), and the lens distance in
     * front of the turret axis.
     */
    public double cameraYawOffsetDeg = 0, cameraPitchDeg = Double.NaN, cameraForwardIn = 0;
    /** Intake and transfer power (0..1), set in "Mechanism Test". 1 = full, as run at the Dec 5 event. */
    public double intakePower = 1, transferPower = 1;
    /** Transfer stall current, amps, measured in "Mechanism Test"; NaN = not measured (current jam check off). */
    public double transferStallAmps = Double.NaN;
    /**
     * Moving shots (MovingShot): average ball speed over the flight (NaN = not calibrated: stop to shoot), feeder-to-release
     * delay, muzzle distance in front of the turret pivot, and the fastest robot speed at which moving shots were VALIDATED.
     */
    public double ballSpeedInPerSec = Double.NaN, releaseDelaySec = 0, muzzleForwardIn = 0, maxMovingShotInPerSec = 15;
    /**
     * Moving shots M1-M5 (Setup 9): OFF by default, so stationary shooting is exactly as before. When ON, a shot while
     * moving aims at the virtual target from the measured flight times, and is only fed while the robot's acceleration
     * is under maxShotAccelInPerSec2. movingCombinedOk = diagonal / driving-while-turning shots were validated.
     */
    public boolean movingShots, movingCombinedOk;
    public double maxShotAccelInPerSec2 = 30;
    /** Manual-shot wrong-way guard, deg (0 = off): refuse a manual shot while the camera sees our HIVE this far off. */
    public double manualWrongWayDeg = 30;
    /** Allowed sideways aim error at the opening, inches (half the opening minus half a ball, measured). */
    public double aimToleranceIn = 3.0;
    /** Hood servo: seconds for a full 0..1 move (estimate until measured). */
    public double hoodFullMoveSec = 0.6;
    /** Steps finished. The TeleOp will not track, or power the hood and compression, until these are done. */
    public boolean turretDone, servosDone, odometryDone;
    /**
     * Flywheel speed loop scaled by 12 V / battery volts (FlywheelPair.BATTERY_COMP). ON unless saved off: that is
     * how the flywheel has always run. BIOBUZZ Tuning page 4, Square.
     */
    public boolean flywheelBatteryComp = true;
    /**
     * BIOBUZZ Match reads each hub once per loop (MANUAL bulk caching) instead of re-reading when a value is read
     * twice (AUTO). ON unless saved off. BIOBUZZ Tuning page 7, Square.
     */
    public boolean manualBulkReads = true;
    /**
     * Camera position resets: nudge Pinpoint's x / y back when clear HIVE sightings show it slipped (a hit). OFF by
     * default; it still measures and shows the gap while off. BIOBUZZ Tuning page 7, Triangle.
     */
    public boolean cameraPoseResets;
    /**
     * Turret hard cap, deg each way from centre (the battery is on the turret). Every OpMode that moves the turret
     * stays inside it; saved turret limits are used only inside it. Default 100. BIOBUZZ Tuning page 7, D-pad.
     */
    public double turretCapDeg = org.firstinspires.ftc.teamcode.turret.TurretCap.DEFAULT_DEG;

    /** Loads the saved settings and applies the saved turret cap ({@link org.firstinspires.ftc.teamcode.turret.TurretCap}). */
    public static MatchSettings load() {
        MatchSettings s = fromText(BringUpStorage.read(FILE));
        org.firstinspires.ftc.teamcode.turret.TurretCap.set(s.turretCapDeg);
        return s;
    }

    /** Parses the saved text; missing keys keep their defaults. Pure logic (desktop-tested). */
    public static MatchSettings fromText(String text) {
        MatchSettings s = new MatchSettings();
        if (text == null) return s;
        Properties p = new Properties();
        try { p.load(new StringReader(text)); } catch (IOException | IllegalArgumentException e) { return s; }
        s.turretSign = num(p, "turretSign", 1) < 0 ? -1 : 1;
        s.cameraSign = num(p, "cameraSign", -1) < 0 ? -1 : 1;
        s.turretSpanDeg = num(p, "turretSpanDeg", s.turretSpanDeg);
        s.turretDegPerSec = num(p, "turretDegPerSec", s.turretDegPerSec);
        s.turretMinPower = Math.max(0, Math.min(0.5, num(p, "turretMinPower", 0)));
        s.aimGain = num(p, "aimGain", s.aimGain);
        s.leadScale = num(p, "leadScale", s.leadScale);
        s.podsSwapped = flag(p, "podsSwapped");
        s.xReversed = flag(p, "xReversed");
        s.yReversed = flag(p, "yReversed");
        s.podX = num(p, "podX", 0);
        s.podY = num(p, "podY", 0);
        s.swingArmPods = flag(p, "swingArmPods");
        s.pinpointTuned = flag(p, "pinpointTuned");
        s.flywheelReversed = flag(p, "flywheelReversed");
        s.cameraYawOffsetDeg = num(p, "cameraYawOffsetDeg", 0);
        s.cameraPitchDeg = num(p, "cameraPitchDeg", Double.NaN);
        s.cameraForwardIn = num(p, "cameraForwardIn", 0);
        s.intakePower = Math.max(0, Math.min(1, num(p, "intakePower", 1)));
        s.transferPower = Math.max(0, Math.min(1, num(p, "transferPower", 1)));
        s.transferStallAmps = num(p, "transferStallAmps", Double.NaN);
        s.ballSpeedInPerSec = num(p, "ballSpeedInPerSec", Double.NaN);
        s.releaseDelaySec = num(p, "releaseDelaySec", 0);
        s.muzzleForwardIn = num(p, "muzzleForwardIn", 0);
        s.maxMovingShotInPerSec = num(p, "maxMovingShotInPerSec", 15);
        s.aimToleranceIn = num(p, "aimToleranceIn", 3.0);
        s.movingShots = flag(p, "movingShots");
        s.movingCombinedOk = flag(p, "movingCombinedOk");
        s.maxShotAccelInPerSec2 = Math.max(0, num(p, "maxShotAccelInPerSec2", 30));
        s.manualWrongWayDeg = Math.max(0, Math.min(180, num(p, "manualWrongWayDeg", 30)));
        s.hoodFullMoveSec = num(p, "hoodFullMoveSec", 0.6);
        s.turretDone = flag(p, "turretDone");
        s.servosDone = flag(p, "servosDone");
        s.odometryDone = flag(p, "odometryDone");
        s.flywheelBatteryComp = p.getProperty("flywheelBatteryComp") == null || flag(p, "flywheelBatteryComp");
        s.manualBulkReads = p.getProperty("manualBulkReads") == null || flag(p, "manualBulkReads");
        s.cameraPoseResets = flag(p, "cameraPoseResets");
        s.turretCapDeg = org.firstinspires.ftc.teamcode.turret.TurretCap.valid(num(p, "turretCapDeg", org.firstinspires.ftc.teamcode.turret.TurretCap.DEFAULT_DEG));
        return s;
    }

    public boolean save() {
        org.firstinspires.ftc.teamcode.turret.TurretCap.set(turretCapDeg);
        return BringUpStorage.write(FILE, toText());
    }

    public String toText() {
        return ("turretSign=" + turretSign + "\ncameraSign=" + cameraSign
                + "\nturretSpanDeg=" + turretSpanDeg + "\nturretDegPerSec=" + turretDegPerSec + "\naimGain=" + aimGain + "\nturretMinPower=" + turretMinPower
                + "\nleadScale=" + leadScale + "\npodsSwapped=" + podsSwapped + "\nxReversed=" + xReversed
                + "\nyReversed=" + yReversed + "\nflywheelReversed=" + flywheelReversed + "\nturretDone=" + turretDone
                + "\npodX=" + podX + "\npodY=" + podY
                + "\nswingArmPods=" + swingArmPods + "\npinpointTuned=" + pinpointTuned + "\nservosDone=" + servosDone + "\nodometryDone=" + odometryDone
                + "\ncameraYawOffsetDeg=" + cameraYawOffsetDeg + "\ncameraPitchDeg=" + cameraPitchDeg + "\ncameraForwardIn=" + cameraForwardIn
                + "\nintakePower=" + intakePower + "\ntransferPower=" + transferPower + "\ntransferStallAmps=" + transferStallAmps
                + "\nballSpeedInPerSec=" + ballSpeedInPerSec + "\nreleaseDelaySec=" + releaseDelaySec + "\nmuzzleForwardIn=" + muzzleForwardIn
                + "\nmaxMovingShotInPerSec=" + maxMovingShotInPerSec + "\naimToleranceIn=" + aimToleranceIn + "\nhoodFullMoveSec=" + hoodFullMoveSec
                + "\nmovingShots=" + movingShots + "\nmovingCombinedOk=" + movingCombinedOk + "\nmaxShotAccelInPerSec2=" + maxShotAccelInPerSec2
                + "\nmanualWrongWayDeg=" + manualWrongWayDeg
                + "\nflywheelBatteryComp=" + flywheelBatteryComp + "\nmanualBulkReads=" + manualBulkReads
                + "\ncameraPoseResets=" + cameraPoseResets
                + "\nturretCapDeg=" + turretCapDeg + "\n");
    }

    public static final String COMPRESSION_FILE = "biobuzz_compression.txt";

    /**
     * Compression calibration: the measured file if there is one; otherwise, once the hood + compression page of
     * BIOBUZZ Tuning is done, the bench pollen/nectar positions the team tuned, with the 0.3 s settle the Dec 5 code
     * used (NOT measured; the screen says so). Otherwise unusable (compression not driven).
     */
    public CompressionController.Calibration compression(ShooterCalibrationStorage.Data bench) {
        // Pollen only (match/GameScope): the plate never moves. It holds the POLLEN setting from BIOBUZZ Tuning page 3
        // all match (load and shoot), so no Setup 5 file and no "open" position are needed.
        if (org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY && servosDone && bench != null && Double.isFinite(bench.pollenCompression)) {
            CompressionController.Calibration fixed = new CompressionController.Calibration();
            fixed.pollenPosition = bench.pollenCompression;
            fixed.nectarPosition = bench.pollenCompression;
            fixed.loadPosition = bench.pollenCompression;
            fixed.safeMin = Math.max(0, bench.pollenCompression - 0.02);
            fixed.safeMax = Math.min(1, bench.pollenCompression + 0.02);
            fixed.fullMoveSec = 0.3;
            fixed.extraSec = 0;
            fixed.verified = false;
            return fixed;
        }
        CompressionController.Calibration c = CompressionController.Calibration.fromText(BringUpStorage.read(COMPRESSION_FILE));
        if (c.usable() || !servosDone || bench == null) return c;
        CompressionController.Calibration legacy = new CompressionController.Calibration();
        legacy.pollenPosition = bench.pollenCompression;
        legacy.nectarPosition = bench.nectarCompression;
        legacy.safeMin = Math.min(bench.pollenCompression, bench.nectarCompression);
        legacy.safeMax = Math.max(bench.pollenCompression, bench.nectarCompression);
        legacy.fullMoveSec = 0.3;
        legacy.extraSec = 0;
        legacy.verified = false;
        return legacy;
    }

    /** The saved turret setup. Also applies the saved turret cap, which its effective limits stay inside. */
    public static TurretSetup turretSetup() {
        load();
        return TurretSetup.fromText(BringUpStorage.read(TurretSetup.FILE));
    }

    public static HiveCalibration hive() { return HiveCalibration.fromText(BringUpStorage.read(HiveCalibration.FILE)); }

    public static ShotTable shots() { return ShotTable.fromText(BringUpStorage.read(SHOTS)); }

    public static org.firstinspires.ftc.teamcode.scoring.FlightTimeTable flightTimes() {
        return org.firstinspires.ftc.teamcode.scoring.FlightTimeTable.fromText(BringUpStorage.read(org.firstinspires.ftc.teamcode.scoring.FlightTimeTable.FILE));
    }

    public static boolean saveFlightTimes(org.firstinspires.ftc.teamcode.scoring.FlightTimeTable t) {
        return BringUpStorage.write(org.firstinspires.ftc.teamcode.scoring.FlightTimeTable.FILE, t.toText());
    }

    public static boolean saveShots(ShotTable t) { return BringUpStorage.write(SHOTS, t.toText()); }

    private static boolean flag(Properties p, String key) { return Boolean.parseBoolean(p.getProperty(key)); }

    private static double num(Properties p, String key, double fallback) {
        try {
            double v = Double.parseDouble(p.getProperty(key, ""));
            return Double.isFinite(v) ? v : fallback;
        } catch (NumberFormatException e) { return fallback; }
    }
}
