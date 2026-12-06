package org.firstinspires.ftc.teamcode.turret;

/**
 * Turret control for the POSITIONAL pinion (Axon in Servo Mode) using MEASURED angle. Pure logic, degrees,
 * + = left. Separate from the continuous-rotation path in {@link RevTurretIO} on purpose.
 *
 * <p>The servo has its own position loop, so this class decides WHERE to send it and WHEN:
 * <ul>
 *   <li>Every command is clamped to the calibrated soft limits; nothing is ever sent past them.</li>
 *   <li>Camera corrections are applied only while the turret is nearly still ({@link #SETTLE_DEG_PER_SEC}): a camera
 *       frame taken mid-move is late and would make the turret hunt.</li>
 *   <li>Changes smaller than {@link #DEADBAND_DEG} are not sent, so a centred target does not make it twitch.</li>
 *   <li>Bad feedback: no new command (the servo holds where it was told last) and {@link Output#fault} is set.</li>
 *   <li>Emergency stop: output disabled (servo limp) until {@link #clearStop()}.</li>
 * </ul>
 */
public final class PositionalTurretController {
    public static final double DEADBAND_DEG = 0.75, SETTLE_DEG_PER_SEC = 25, MAX_LEAD_DEG = 15;

    public enum Mode { HOLD_CENTER, MANUAL, AUTO_ANGLE, AUTO_CAMERA }

    public static final class Output {
        /** Turret angle the servo should be at; NaN = send nothing new. */
        public double commandDeg = Double.NaN;
        /** Turn the servo's PWM off (emergency stop). */
        public boolean disable;
        public boolean fault, atLimit;
        public String status = "";
    }

    private final double minDeg, maxDeg;
    private double last = Double.NaN;
    private boolean stopped;

    public PositionalTurretController(double minDeg, double maxDeg) {
        if (!(minDeg < 0 && maxDeg > 0)) throw new IllegalArgumentException("soft limits must straddle 0");
        this.minDeg = minDeg;
        this.maxDeg = maxDeg;
    }

    public void emergencyStop() { stopped = true; }
    public void clearStop() { stopped = false; last = Double.NaN; }
    public double lastCommandDeg() { return last; }

    /**
     * @param value MANUAL: deg/s wanted. AUTO_ANGLE: turret angle wanted. AUTO_CAMERA: camera error to the target,
     *              deg, + = target is LEFT of the camera's centre (NaN = no valid target: hold).
     */
    public Output update(Mode mode, double value, boolean feedbackOk, double measuredDeg, double velocityDegPerSec, double dt) {
        Output o = new Output();
        if (stopped) { o.disable = true; o.status = "EMERGENCY STOP"; return o; }
        if (!feedbackOk || !Double.isFinite(measuredDeg)) { o.fault = true; o.status = "FEEDBACK BAD: holding last command"; return o; }
        double want;
        switch (mode) {
            case MANUAL: {
                // Start from the measured angle when the last command is far from it, so the stick never "winds up".
                double base = Double.isFinite(last) && Math.abs(last - measuredDeg) < MAX_LEAD_DEG ? last : measuredDeg;
                want = Double.isFinite(value) ? base + value * Math.max(0, dt) : base;
                o.status = "MANUAL";
                break;
            }
            case AUTO_ANGLE:
                want = Double.isFinite(value) ? value : (Double.isFinite(last) ? last : measuredDeg);
                o.status = Double.isFinite(value) ? "AIMING" : "NO TARGET: holding";
                break;
            case AUTO_CAMERA:
                if (!Double.isFinite(value)) { o.status = "NO TARGET: holding"; return o; }
                if (Math.abs(velocityDegPerSec) > SETTLE_DEG_PER_SEC) { o.status = "SETTLING"; return o; }
                want = measuredDeg + value;
                o.status = "TRACKING";
                break;
            default:
                want = 0;
                o.status = "HOLD CENTRE";
        }
        double clamped = Math.max(minDeg, Math.min(maxDeg, want));
        o.atLimit = clamped != want;
        boolean auto = mode == Mode.AUTO_ANGLE || mode == Mode.AUTO_CAMERA;
        if (auto && Double.isFinite(last) && Math.abs(clamped - last) < DEADBAND_DEG) return o;
        if (Double.isFinite(last) && clamped == last) return o;
        last = clamped;
        o.commandDeg = clamped;
        return o;
    }
}
