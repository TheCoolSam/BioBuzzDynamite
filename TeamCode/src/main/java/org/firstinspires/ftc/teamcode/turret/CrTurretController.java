package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.turret.feedback.TurretMeasurement;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Makes the Axon in CONTINUOUS ROTATION mode act like a multi-turn position servo, using whichever feedback backend
 * is configured ({@link TurretMeasurement}). Pure logic: returns the CR power to send.
 *
 * <ul>
 *   <li>Trapezoidal motion profile (max speed, max acceleration) from the measured angle to the target.</li>
 *   <li>PD on the profiled position, velocity feedforward, measured-velocity damping.</li>
 *   <li>Static-friction compensation (kS, calibrated "just moves" power) only outside the hold band, so it does not
 *       buzz when aimed; calibrated CR neutral offset.</li>
 *   <li>Soft limits that shrink by the measured stopping distance: near a limit the profile is braked so the turret
 *       stops inside it. Targets are clamped, never wrapped: it can never take a "short way" through the rear.</li>
 *   <li>Outside a soft limit it only accepts power back toward the inside.</li>
 *   <li>Stall: high power, no movement, for a while = latched fault, output off.</li>
 *   <li>Invalid or unreferenced feedback = output off at once. It never drives "back to centre" without an angle.</li>
 *   <li>Emergency stop = output off until {@link #clearStop()}.</li>
 * </ul>
 */
public final class CrTurretController {
    public enum Mode { HOLD, POSITION, MANUAL_VELOCITY }

    public static final class Config {
        public double softMinDeg = -60, softMaxDeg = 60;
        /** Power per degree of profiled-position error, per deg/s of profiled velocity (feedforward), per deg/s of measured velocity (damping). */
        public double kP = 0.02, kV = 0.0, kD = 0.0008;
        /** Power that only just starts the turret moving (Setup 4), and the CR neutral offset (power that holds still). */
        public double kS = 0.0, neutral = 0.0;
        public double maxPower = 0.8, maxVelDegPerSec = 300, maxAccelDegPerSec2 = 1500;
        /** Measured braking deceleration at maxPower reversed, deg/s^2 (Setup 4). Used for the stopping-distance limit. */
        public double brakeDegPerSec2 = 1500;
        /** Inside this error the turret is "on target" and kS is not applied. */
        public double holdBandDeg = 0.6;
        public double stallPower = 0.35, stallMinDegPerSec = 4, stallSec = 0.6;

        public List<String> problems() {
            List<String> p = new ArrayList<String>();
            if (!(softMinDeg < 0 && softMaxDeg > 0 && softMaxDeg - softMinDeg < 350)) p.add("soft limits must straddle 0 and be under 350 deg apart");
            if (!(maxPower > 0 && maxPower <= 1)) p.add("max power must be in (0, 1]");
            if (!(maxVelDegPerSec > 0 && maxAccelDegPerSec2 > 0 && brakeDegPerSec2 > 0)) p.add("speed, acceleration and braking must be positive");
            if (!(Math.abs(neutral) < 0.2)) p.add("neutral offset over 0.2: recalibrate the CR neutral");
            return p;
        }
    }

    public static final class Output {
        public double power;
        public double profiledDeg = Double.NaN;
        public boolean atLimit, onTarget, fault;
        public String status = "";
    }

    private final Config c;
    private double profPos = Double.NaN, profVel;
    private boolean stopped, stallFault;
    private double stallSince = Double.NaN;

    public CrTurretController(Config c) {
        if (!c.problems().isEmpty()) throw new IllegalArgumentException(c.problems().get(0));
        this.c = c;
    }

    public void emergencyStop() { stopped = true; }

    /** Release the emergency stop and any stall fault; the profile restarts from the measured angle. */
    public void clearStop() { stopped = false; stallFault = false; stallSince = Double.NaN; profPos = Double.NaN; }

    public boolean stopped() { return stopped; }

    public Config config() { return c; }

    /**
     * @param value POSITION: target angle, deg (+ left); MANUAL_VELOCITY: deg/s; HOLD: ignored
     */
    public Output update(Mode mode, double value, TurretMeasurement m, double dt) {
        Output o = new Output();
        dt = Math.max(1e-3, Math.min(0.1, dt));
        if (stopped) { profPos = Double.NaN; o.status = "EMERGENCY STOP"; return o; }
        if (stallFault) { o.fault = true; o.status = "STALLED: output off (driver 2 Share twice to retry)"; return o; }
        if (m == null || !m.usable()) {
            profPos = Double.NaN;
            o.fault = true;
            o.status = "NO TRUSTED ANGLE: turret stopped (" + (m == null ? "no feedback" : m.fault) + ")";
            return o;
        }
        double x = m.angleDeg, v = m.velocityDegPerSec;
        if (Double.isNaN(profPos)) { profPos = Math.max(c.softMinDeg, Math.min(c.softMaxDeg, x)); profVel = 0; }

        double target;
        switch (mode) {
            case POSITION: target = Double.isFinite(value) ? value : profPos; break;
            case MANUAL_VELOCITY: {
                double w = Double.isFinite(value) ? Math.max(-c.maxVelDegPerSec, Math.min(c.maxVelDegPerSec, value)) : 0;
                // Lead the profile a short way in the stick's direction; it stops as soon as the stick is released.
                target = w == 0 ? profPos : profPos + w * 0.25;
                break;
            }
            default: target = profPos; break;
        }
        target = Math.max(c.softMinDeg, Math.min(c.softMaxDeg, target));
        o.atLimit = target <= c.softMinDeg + 0.01 || target >= c.softMaxDeg - 0.01;

        // Trapezoidal profile toward target (never across a limit: target is clamped and profPos starts inside).
        double err = target - profPos;
        double stopDist = profVel * profVel / (2 * c.maxAccelDegPerSec2);
        double want;
        if (Math.abs(err) <= stopDist && Math.signum(err) == Math.signum(profVel)) want = 0;   // brake into the target
        else want = Math.signum(err) * c.maxVelDegPerSec;
        // Stopping-distance soft limit, with the measured braking.
        double maxUp = Math.sqrt(Math.max(0, 2 * c.brakeDegPerSec2 * (c.softMaxDeg - profPos)));
        double maxDown = Math.sqrt(Math.max(0, 2 * c.brakeDegPerSec2 * (profPos - c.softMinDeg)));
        want = Math.max(-maxDown, Math.min(maxUp, want));
        double dv = want - profVel, maxDv = c.maxAccelDegPerSec2 * dt;
        profVel += Math.max(-maxDv, Math.min(maxDv, dv));
        double next = profPos + profVel * dt;
        if ((next - target) * (profPos - target) <= 0 && Math.abs(profVel) <= c.maxAccelDegPerSec2 * dt * 2) { next = target; profVel = 0; }
        profPos = Math.max(c.softMinDeg, Math.min(c.softMaxDeg, next));
        o.profiledDeg = profPos;

        double e = profPos - x;
        double power = c.kP * e + c.kV * profVel - c.kD * v;
        o.onTarget = Math.abs(target - x) <= c.holdBandDeg && Math.abs(v) < 10;
        if (Math.abs(e) > c.holdBandDeg && power != 0) power += Math.signum(power) * c.kS;
        power = Math.max(-c.maxPower, Math.min(c.maxPower, power));
        // Outside a soft limit: only allow power back toward the inside.
        if (x > c.softMaxDeg + 1 && power > 0) power = 0;
        if (x < c.softMinDeg - 1 && power < 0) power = 0;

        // Stall: pushing hard, not moving.
        if (Math.abs(power) >= c.stallPower && Math.abs(v) < c.stallMinDegPerSec) {
            if (Double.isNaN(stallSince)) stallSince = m.timeSec;
            if (m.timeSec - stallSince >= c.stallSec) { stallFault = true; o.fault = true; o.status = "STALLED"; return o; }
        } else stallSince = Double.NaN;

        o.power = power + c.neutral;
        o.status = String.format(Locale.US, "%s -> %.1f deg (at %.1f)%s", mode, target, x, o.atLimit ? " AT LIMIT" : "");
        return o;
    }
}
