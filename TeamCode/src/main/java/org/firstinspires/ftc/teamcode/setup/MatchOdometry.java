package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;

import java.util.List;

/** The Pinpoint, with the pods allowed in either port. Everything reads NaN or 0 when it is missing. */
public final class MatchOdometry {
    /** The auto's "straight ahead", kept so field-centric driving is right the moment TeleOp starts. */
    private static double forwardDeg;
    private static long autoNanos;

    private final GoBildaPinpointDriver device;
    private final MatchSettings settings;
    private double heading = Double.NaN, yawRate, x, y, vx, vy, lastSec = Double.NaN;
    /** Camera position resets: added to the Pinpoint's x / y (see {@link #nudge}). Cleared by a re-zero. */
    private double offX, offY;
    private int resets;
    private double[] beforeReset;

    /** The robot must be standing still: the gyro calibrates (except in TeleOp right after an auto). */
    public MatchOdometry(HardwareMap map, MatchSettings settings, List<String> missing, boolean teleOp) {
        this.settings = settings;
        GoBildaPinpointDriver d = null;
        try {
            d = map.get(GoBildaPinpointDriver.class, PedroConstants.PINPOINT_NAME);
            d.setEncoderResolution(settings.swingArmPods ? GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD
                    : GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            d.setOffsets(settings.podX, settings.podY, DistanceUnit.INCH);
        } catch (RuntimeException e) { missing.add(PedroConstants.PINPOINT_NAME); d = null; }
        device = d;
        applyDirections();
        boolean afterAuto = teleOp && autoNanos != 0 && System.nanoTime() - autoNanos < 300e9;
        if (device != null && !afterAuto) { device.resetPosAndIMU(); forwardDeg = 0; }
    }

    public void applyDirections() {
        if (device != null) device.setEncoderDirections(settings.xReversed ? EncoderDirection.REVERSED : EncoderDirection.FORWARD,
                settings.yReversed ? EncoderDirection.REVERSED : EncoderDirection.FORWARD);
    }

    /** Call once per loop. */
    public void update(double nowSec) {
        if (device == null) return;
        double h, r, dx, dy;
        try {
            device.update();
            h = device.getHeading(AngleUnit.DEGREES);
            r = device.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
            dx = device.getPosX(DistanceUnit.INCH);
            dy = device.getPosY(DistanceUnit.INCH);
        } catch (RuntimeException e) { heading = Double.NaN; yawRate = vx = vy = 0; return; }
        if (!Double.isFinite(h + r + dx + dy)) { heading = Double.NaN; yawRate = vx = vy = 0; return; }
        // Swapped pods: the device's frame is ours turned a quarter turn, so its position is too.
        double nx = settings.podsSwapped ? dy : dx, ny = settings.podsSwapped ? -dx : dy;
        double dt = nowSec - lastSec;
        if (dt > 0.001 && dt < 0.3) {
            vx += 0.3 * ((nx - x) / dt - vx);
            vy += 0.3 * ((ny - y) / dt - vy);
        } else { vx = vy = 0; }
        x = nx; y = ny; lastSec = nowSec; heading = h; yawRate = r;
    }

    /**
     * Heading in the SAME frame as {@link #x()}/{@link #y()} (the Pinpoint's own frame), deg + left. Use this with x/y
     * for anything stored in the field frame (HIVE memory, pose history): {@link #headingDeg()} is offset by the
     * driver's "forward" and would mix two frames once forward is not 0.
     */
    public double poseHeadingDeg() { return heading; }

    /** Number of pose resets so far (consumers holding field-frame data compare and call their reset). */
    public int resets() { return resets; }

    /** Pose {x, y, poseHeading} just before the last reset (null if none / unknown). */
    public double[] poseBeforeReset() { return beforeReset; }

    /** Degrees, + = left, 0 = the direction set by {@link #setForward()}. NaN if unavailable. */
    public double headingDeg() { return heading - forwardDeg; }

    /** Position since power-up (or the auto start), inches, Pinpoint frame; NaN-free only while usable(). */
    public double x() { return usable() ? x + offX : Double.NaN; }
    public double y() { return usable() ? y + offY : Double.NaN; }

    /** Shift x / y by a camera position reset, inches. Speeds are unaffected (they come from the raw Pinpoint). */
    public void nudge(double dx, double dy) { if (Double.isFinite(dx) && Double.isFinite(dy)) { offX += dx; offY += dy; } }

    /** Total camera correction so far, inches {x, y}. */
    public double[] nudgeTotal() { return new double[]{offX, offY}; }

    /** Turning speed, deg/s, + = left. */
    public double yawRateDeg() { return yawRate; }

    /** "The way the robot faces now is forward." */
    public void setForward() { if (Double.isFinite(heading)) forwardDeg = heading; }

    /** The auto is starting: remember its forward for TeleOp. */
    public void autoStarted() { setForward(); autoNanos = System.nanoTime(); }

    /** Same, when Pedro has just set the Pinpoint's heading to 0. */
    public void autoStartedAtZero() { forwardDeg = 0; autoNanos = System.nanoTime(); }

    /** Inches moved along / to the right of "forward" since power-up. Use differences. */
    public double alongIn() { double a = Math.toRadians(forwardDeg); return (x + offX) * Math.cos(a) + (y + offY) * Math.sin(a); }
    public double rightIn() { double a = Math.toRadians(forwardDeg); return (x + offX) * Math.sin(a) - (y + offY) * Math.cos(a); }

    /** Robot speed along its own front / to its own left, in/s. Zero until the pods have been checked. */
    public double speedForward() { double a = Math.toRadians(heading); return usable() ? vx * Math.cos(a) + vy * Math.sin(a) : 0; }
    public double speedLeft() { double a = Math.toRadians(heading); return usable() ? vy * Math.cos(a) - vx * Math.sin(a) : 0; }

    /** True when distances can be trusted. */
    public boolean usable() { return settings.odometryDone && Double.isFinite(heading); }

    /** Raw device position, inches (for the pod check). */
    public double[] raw() {
        if (device == null) return null;
        device.update();
        return new double[]{device.getPosX(DistanceUnit.INCH), device.getPosY(DistanceUnit.INCH)};
    }

    /** Zero position and gyro. Robot still for half a second. */
    public void recalibrate() {
        if (device != null) {
            beforeReset = Double.isFinite(heading) ? new double[]{x + offX, y + offY, heading} : null;
            offX = offY = 0;
            resets++;
            device.resetPosAndIMU(); forwardDeg = 0; lastSec = Double.NaN;
        }
    }
}
