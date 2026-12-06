package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.match.AllianceColor;
import org.firstinspires.ftc.teamcode.turret.TurretHardwareConfig;
import org.firstinspires.ftc.teamcode.turret.TurretTravel;
import org.firstinspires.ftc.teamcode.turret.VisionAimController;

import java.util.List;
import java.util.Locale;

/**
 * Turret and Limelight, no feedback wire. The camera rides on the turret, so aiming is just "turn until the tag
 * is in the middle". The pinion may be configured as a Servo (angle known) or a Continuous Rotation Servo
 * (angle estimated). Start every OpMode with the turret on its centre mark.
 */
public final class MatchTurret {
    public static final PwmControl.PwmRange AXON = new PwmControl.PwmRange(500, 2500, 20000);
    private static final double FULL = 210, LOST_SEC = 1.5;

    private final MatchSettings settings;
    private final VisionAimController aim = new VisionAimController();
    private final TurretTravel travel;
    private CRServo cr;
    private Servo servo;
    private Limelight3A camera;
    private int group = -1, onlyTag = -1, centralTag = -1;
    private double centralDeg, hiveDeg = Double.NaN;
    private long groupNanos;
    private double sinceTag = 99;
    private boolean locked;

    /** Degrees to the tag (+ = right), NaN if none. */
    public double txDeg = Double.NaN;
    /** Inches from the camera to the tag, NaN if none. */
    public double rangeIn = Double.NaN;

    public MatchTurret(HardwareMap map, MatchSettings settings, List<String> missing) {
        this.settings = settings;
        try { cr = map.get(CRServo.class, TurretHardwareConfig.SERVO_NAME); cr.setPower(0); }
        catch (RuntimeException notContinuous) {
            cr = null;
            try {
                servo = map.get(Servo.class, TurretHardwareConfig.SERVO_NAME);
                if (servo instanceof PwmControl) { ((PwmControl) servo).setPwmRange(AXON); ((PwmControl) servo).setPwmDisable(); }
            } catch (RuntimeException e) { missing.add(TurretHardwareConfig.SERVO_NAME); }
        }
        if (cr instanceof PwmControl) ((PwmControl) cr).setPwmRange(AXON);
        try { camera = map.get(Limelight3A.class, "limelight"); camera.pipelineSwitch(0); camera.start(); }
        catch (RuntimeException e) { camera = null; missing.add("limelight"); }
        // Positional: the servo's own travel is the limit. Continuous: only an estimate, so stop well short.
        travel = new TurretTravel(cr != null ? 105 : Math.max(10, Math.min(130, settings.turretSpanDeg / 2 - 3)));
    }

    public boolean continuous() { return cr != null; }

    /** Call at START, with the turret on its mark. */
    public void start() {
        travel.zero();
        if (servo != null) {
            servo.setPosition(0.5);
            if (servo instanceof PwmControl) ((PwmControl) servo).setPwmEnable();
        }
    }

    public void stop() {
        if (cr != null) cr.setPower(0);
        if (camera != null) camera.stop();
    }

    /** The turret is on its mark right now. */
    public void zero() { travel.zero(); }

    public double angleDeg() { return travel.angleDeg(); }

    public boolean locked() { return locked; }

    /** Tuning: flips what the code calls left and right, without changing how it follows a tag. */
    public void flipLeftRight() { settings.cameraSign = -settings.cameraSign; settings.turretSign = -settings.turretSign; }

    /** Which group of tags is being aimed at, -1 if none. */
    public int group() { return group; }

    /** Reads the camera. UNKNOWN alliance looks at either HIVE's tags (tuning only). */
    public void look(AllianceColor alliance) {
        txDeg = rangeIn = Double.NaN;
        centralTag = -1;
        centralDeg = 99;
        LLResult r = camera == null ? null : camera.getLatestResult();
        if (r == null || !r.isValid() || r.getStaleness() > 100 || r.getFiducialResults() == null) return;
        int first = alliance == AllianceColor.BLUE ? 38 : 30, last = alliance == AllianceColor.RED ? 37 : 45;
        // Each HIVE cell has a group of 4 tags (30-33, 34-37, ...). Aim at the middle of one group and stay on it:
        // another group only takes over after this one has been out of view for a while.
        double[] tx = new double[4], dist = new double[4];
        int[] seen = new int[4], ranged = new int[4];
        for (LLResultTypes.FiducialResult t : r.getFiducialResults()) {
            int id = t.getFiducialId();
            if (id < first || id > last || (onlyTag >= 0 && id != onlyTag)) continue;
            int g = (id - 30) / 4;
            tx[g] += t.getTargetXDegrees();
            seen[g]++;
            if (Math.abs(t.getTargetXDegrees()) < centralDeg) { centralDeg = Math.abs(t.getTargetXDegrees()); centralTag = id; }
            if (t.getTargetPoseCameraSpace() != null) {
                Position p = t.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
                double d = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
                if (d > 5) { dist[g] += d; ranged[g]++; }
            }
        }
        long now = System.nanoTime();
        int best = -1;
        for (int g = 0; g < 4; g++) if (seen[g] > 0 && (best < 0 || Math.abs(tx[g] / seen[g]) < Math.abs(tx[best] / seen[best]))) best = g;
        if (best < 0) return;
        if (group >= 0 && best != group) {
            if (seen[group] > 0) best = group;
            else if (now - groupNanos < 700_000_000L) return;
        }
        group = best;
        groupNanos = now;
        txDeg = settings.cameraSign * tx[best] / seen[best];
        if (ranged[best] > 0) rangeIn = dist[best] / ranged[best];
    }

    /**
     * Moves the turret. Call after {@link #look}.
     *
     * @param manualDegPerSec driver's turn rate, + = right; anything but 0 overrides tracking
     * @param track           follow the tag (ignored until the turret has been calibrated)
     * @param yawRateDeg      how fast the robot is turning, + = left: the turret turns back by the same amount
     * @param leftDeg         aim this far left of the tag
     */
    public void move(double manualDegPerSec, boolean track, double yawRateDeg, double leftDeg, double dt) {
        move(manualDegPerSec, track, yawRateDeg, leftDeg, dt, Double.NaN);
    }

    /**
     * As above, with the robot heading (deg, + = left, NaN if unknown). Each time the tag is seen the turret
     * remembers which way the HIVE is on the field; out of view, it keeps pointing that way as the robot turns
     * (as far as its travel allows) instead of going back to the middle.
     */
    public void move(double manualDegPerSec, boolean track, double yawRateDeg, double leftDeg, double dt, double headingDeg) {
        VisionAimController.Config c = new VisionAimController.Config();
        c.kP = Math.max(0, settings.aimGain) / FULL;
        c.kD = c.kP / 30;
        c.maxPower = 0.6;
        c.aimOffsetDeg = leftDeg;
        aim.setConfig(c);
        if (manualDegPerSec != 0) group = -1;   // the driver is choosing: take whatever is in the middle afterwards
        boolean seen = Double.isFinite(txDeg);
        VisionAimController.Output out = aim.update(seen, txDeg, dt);
        sinceTag = seen ? 0 : sinceTag + dt;
        boolean auto = manualDegPerSec == 0 && track && settings.turretDone;
        locked = auto && out.locked;

        if (seen && Double.isFinite(headingDeg)) hiveDeg = headingDeg - travel.angleDeg() - txDeg;
        double rate = manualDegPerSec;
        if (auto && sinceTag < LOST_SEC) rate = out.demand * FULL + yawRateDeg;
        else if (auto && Double.isFinite(hiveDeg) && Double.isFinite(headingDeg)) {
            double want = headingDeg - hiveDeg;
            want = want - 360 * Math.round(want / 360);                       // the short way round
            want = Math.max(-travel.limitDeg, Math.min(travel.limitDeg, want));
            rate = Math.max(-120, Math.min(120, 4 * (want - travel.angleDeg())));
        } else if (auto) rate = Math.max(-60, Math.min(60, -3 * travel.angleDeg()));   // never seen: back to the middle
        drive(travel.step(rate, dt));
    }

    /** Tuning only: this much power, no limits. Continuous pinion only. */
    public void raw(double power) { if (cr != null) cr.setPower(clip(power)); }

    /** Stop where it is. */
    public void hold() { if (cr != null) cr.setPower(0); }

    /** Back to the centre mark (end of the auto, so TeleOp starts from it). */
    public void center(double dt) { locked = false; drive(travel.step(Math.max(-90, Math.min(90, -4 * travel.angleDeg())), dt)); }

    private void drive(double degPerSec) {
        // Friction: add the power that only just moves the turret, fading out near zero so it does not buzz when aimed.
        double push = settings.turretMinPower * Math.max(-1, Math.min(1, degPerSec / 6));
        if (cr != null) cr.setPower(clip(settings.turretSign * (degPerSec / settings.turretDegPerSec + push)));
        if (servo != null) servo.setPosition(position(travel.angleDeg()));
    }

    private double position(double deg) { return Math.max(0, Math.min(1, 0.5 + settings.turretSign * deg / settings.turretSpanDeg)); }

    private static double clip(double v) { return Math.max(-1, Math.min(1, v)); }

    public String describe() {
        return String.format(Locale.US, "%s%.0f deg%s | %s", cr != null ? "about " : "", travel.angleDeg(), travel.atLimit() ? " AT LIMIT" : "",
                !Double.isFinite(txDeg) ? "no tag" : String.format(Locale.US, "%s%.1f deg off, %.0f in", locked ? "LOCKED " : "tags ", txDeg, rangeIn));
    }

    // ---------------------------------------------------------------- calibration (tuning OpMode)
    /** Lets the calibration wait without knowing about OpModes. */
    public interface Waiter { boolean sleep(long ms); }

    /**
     * Turret on its mark, robot still, one HIVE tag in view about 5 ft away. Moves a little each way and uses how
     * far the tag moved in the picture to learn the direction and the scale. Returns what happened.
     */
    public String calibrate(Waiter w) {
        // Watch one single tag the whole time: a different tag says nothing about which way the turret turned.
        onlyTag = -1;
        group = -1;
        for (int i = 0; i < 20 && onlyTag < 0; i++) { look(AllianceColor.UNKNOWN); onlyTag = centralTag; if (!w.sleep(30)) return "Stopped"; }
        if (onlyTag < 0) return "FAILED: no HIVE tag in view";
        try { return measure(w); } finally { onlyTag = -1; group = -1; }
    }

    private String measure(Waiter w) {
        if (cr == null && servo == null) return "No turret servo";
        int sign = 1;
        double moved, used;
        travel.zero();
        if (servo != null) {
            double swing = 10 / settings.turretSpanDeg;
            servo.setPosition(0.5 - swing);
            if (!w.sleep(900)) return "Stopped";
            double a = averageTx(w);
            servo.setPosition(0.5 + swing);
            boolean ok = w.sleep(900);
            double b = ok ? averageTx(w) : Double.NaN;
            servo.setPosition(0.5);
            moved = b - a;
            used = 2 * swing;
        } else {
            // Small nudges, a little stronger each time, until the tag moves: that is the friction.
            double p1 = 0, m1 = 0;
            for (double p = 0.05; p <= 0.5 && p1 == 0; p += 0.04) {
                m1 = nudge(w, p);
                if (!Double.isFinite(m1)) return "FAILED: the tag was not visible the whole time";
                if (Math.abs(m1) >= 2) p1 = p;
            }
            if (p1 == 0) return "FAILED: the tag barely moved. Is the turret turning?";
            // One more, stronger: confirms the direction and gives the speed.
            moved = nudge(w, p1 + 0.06);
            if (!Double.isFinite(moved)) return "FAILED: the tag was not visible the whole time";
            if (Math.abs(moved) < 2 || moved * m1 < 0) return "FAILED: it did not turn the same way twice. Robot still? Try again.";
            double speed = Math.max(100, Math.min(400, (Math.abs(moved) - Math.abs(m1)) / 0.25 / 0.06));
            settings.turretMinPower = 0.9 * Math.max(0, p1 - Math.abs(m1) / 0.25 / speed);
            used = Math.abs(moved) / speed;
        }
        if (!Double.isFinite(moved)) return "FAILED: the tag was not visible the whole time";
        if (Math.abs(moved) < 2) return "FAILED: the tag barely moved. Is the turret turning?";
        // Turning right makes the tag slide left in the picture.
        if (moved > 0) sign = -1;
        double perUnit = Math.abs(moved) / used;
        if (servo != null && (perUnit < 40 || perUnit > 500)) return String.format(Locale.US, "FAILED: %.0f deg per servo travel makes no sense", perUnit);
        settings.turretSign = sign;
        if (servo != null) settings.turretSpanDeg = perUnit; else settings.turretDegPerSec = perUnit;
        settings.turretDone = true;
        settings.save();
        return servo != null ? String.format(Locale.US, "SAVED: turret reaches %.0f deg each way. Restart this OpMode to use the new limit.", perUnit / 2)
                : String.format(Locale.US, "SAVED: about %.0f deg/s at full power", perUnit);
    }

    /** Turns a little and back. Returns how far the tag moved in the picture, NaN if it was lost. */
    private double nudge(Waiter w, double power) {
        double a = averageTx(w);
        if (!Double.isFinite(a)) return Double.NaN;
        cr.setPower(power);
        boolean ok = w.sleep(250);
        cr.setPower(0);
        ok = ok && w.sleep(500);
        double b = ok ? averageTx(w) : Double.NaN;
        if (!ok) return Double.NaN;
        cr.setPower(-power);
        w.sleep(250);
        cr.setPower(0);
        w.sleep(500);
        return b - a;
    }

    /** One small turn to what the code thinks is RIGHT, then back, so a person can confirm it. */
    public void showRight(Waiter w) {
        if (servo != null) { servo.setPosition(position(15)); w.sleep(900); servo.setPosition(0.5); }
        if (cr != null) { double p = (settings.turretMinPower + Math.min(0.3, 40 / settings.turretDegPerSec)) * settings.turretSign; cr.setPower(p); w.sleep(250); cr.setPower(0); w.sleep(500); cr.setPower(-p); w.sleep(250); cr.setPower(0); }
    }

    private double averageTx(Waiter w) {
        double sum = 0;
        int n = 0;
        for (int i = 0; i < 12; i++) {
            look(AllianceColor.UNKNOWN);
            if (Double.isFinite(txDeg)) { sum += txDeg; n++; }
            if (!w.sleep(30)) return Double.NaN;
        }
        return n >= 6 ? sum / n : Double.NaN;
    }
}
