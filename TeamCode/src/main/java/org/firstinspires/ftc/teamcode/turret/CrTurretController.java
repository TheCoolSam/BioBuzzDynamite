package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.turret.feedback.TurretMeasurement;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Makes the Axon in CONTINUOUS ROTATION mode act like a multi-turn position servo, using whichever feedback backend
 * is configured ({@link TurretMeasurement}). Pure logic: returns the CR power to send. The ONE turret controller used
 * by BIOBUZZ Match, both autos and Setup 4b/4c.
 *
 * <ul>
 *   <li>Trapezoidal motion profile (max speed, max acceleration) from the measured angle to the target. The profile
 *       moves WITH a moving target ({@code targetRateDegPerSec}: chassis yaw counter-rotation and the bearing change
 *       from translation), so tracking is feedforward and vision only trims the residual.</li>
 *   <li>PD (+ optional bounded I with anti-windup) on the profiled position, velocity and acceleration feedforward,
 *       measured-velocity damping. Gain is softened inside the hold band (no chatter on target).</li>
 *   <li>Static-friction compensation, asymmetric if measured (kS+ / kS-), only outside the hold band; calibrated CR
 *       neutral. The FINAL power (after neutral and friction) is bounded by maxPower.</li>
 *   <li>Two stopping protections: the profile is braked by the measured braking deceleration so it stops inside the
 *       soft limits, AND the MEASURED angle/velocity (+ measurement uncertainty) is checked every loop: if the turret
 *       itself would coast past a limit, outward power is removed and a bounded reverse brake is applied.</li>
 *   <li>Targets are clamped, never wrapped: it can never take a "short way" through the rear sector.</li>
 *   <li>Stall (high power, no movement) = latched fault, output off. Invalid or unreferenced feedback = output off at
 *       once (never drives "back to centre" blind). Emergency stop = output off until {@link #clearStop()}.</li>
 *   <li>A faulted or stopped controller is never "on target".</li>
 * </ul>
 */
public final class CrTurretController {
    public enum Mode { HOLD, POSITION, MANUAL_VELOCITY }

    public static final class Config {
        public double softMinDeg = -60, softMaxDeg = 60;
        /** Power per degree of profiled-position error, per deg/s of profiled velocity (feedforward), per deg/s of measured velocity (damping). */
        public double kP = 0.02, kV = 0.0, kD = 0.0008;
        /** Acceleration feedforward, power per deg/s^2 (Setup 4c fit; 0 = off). */
        public double kA = 0.0;
        /** Optional integral, power per deg*s, and the most it may add (anti-windup). 0 = off (default). */
        public double kI = 0.0, iLimit = 0.08;
        /** Power that only just starts the turret moving (Setup 4), and the CR neutral offset (power that holds still). */
        public double kS = 0.0, neutral = 0.0;
        /** Measured breakaway per direction (Setup 4c). NaN = use kS for both. */
        public double kSLeft = Double.NaN, kSRight = Double.NaN;
        /** Inside the hold band the P gain is multiplied by this (adaptive small-motion gain). */
        public double holdGainScale = 0.6;
        public double maxPower = 0.8, maxVelDegPerSec = 300, maxAccelDegPerSec2 = 1500;
        /** Measured braking deceleration at maxPower reversed, deg/s^2 (Setup 4). Used for the stopping-distance limit. */
        public double brakeDegPerSec2 = 1500;
        /** Inside this error the turret is "on target" and kS is not applied. */
        public double holdBandDeg = 0.6;
        public double stallPower = 0.35, stallMinDegPerSec = 4, stallSec = 0.6;
        /** Extra margin for the measured stopping check, deg (on top of the measurement uncertainty). */
        public double stopMarginDeg = 1.0;
        /** Most reverse power the measured stopping check may apply. */
        public double maxBrakePower = 0.4;

        public List<String> problems() {
            List<String> p = new ArrayList<String>();
            if (!(softMinDeg < 0 && softMaxDeg > 0 && softMaxDeg - softMinDeg < 350)) p.add("soft limits must straddle 0 and be under 350 deg apart");
            if (!(maxPower > 0 && maxPower <= 1)) p.add("max power must be in (0, 1]");
            if (!(maxVelDegPerSec > 0 && maxAccelDegPerSec2 > 0 && brakeDegPerSec2 > 0)) p.add("speed, acceleration and braking must be positive");
            if (!(Math.abs(neutral) < 0.2)) p.add("neutral offset over 0.2: recalibrate the CR neutral");
            if (!(kP >= 0 && kV >= 0 && kD >= 0 && kA >= 0 && kI >= 0 && kS >= 0)) p.add("gains must be finite and not negative");
            if (!(iLimit >= 0 && iLimit <= 0.3)) p.add("integral limit must be 0..0.3");
            if (!(maxBrakePower >= 0 && maxBrakePower <= maxPower)) p.add("brake power must be 0..maxPower");
            return p;
        }

        double kS(double sign) {
            double v = sign > 0 ? kSLeft : kSRight;
            return Double.isFinite(v) && v >= 0 ? v : kS;
        }
    }

    public static final class Output {
        public double power;
        public double profiledDeg = Double.NaN;
        public boolean atLimit, onTarget, fault;
        /** The measured stopping check removed or reversed power this loop. */
        public boolean braking;
        public String status = "";
    }

    private final Config c;
    private double profPos = Double.NaN, profVel, lastProfVel, integral;
    private boolean stopped, stallFault;
    private double stallSince = Double.NaN;
    private String faultWhy = "";

    public CrTurretController(Config c) {
        if (!c.problems().isEmpty()) throw new IllegalArgumentException(c.problems().get(0));
        this.c = c;
    }

    public void emergencyStop() { stopped = true; integral = 0; }

    /** Release the emergency stop and any stall fault; the profile restarts from the measured angle. Explicit operator action only. */
    public void clearStop() { stopped = false; stallFault = false; stallSince = Double.NaN; profPos = Double.NaN; integral = 0; faultWhy = ""; }

    public boolean stopped() { return stopped; }

    public boolean faulted() { return stallFault; }

    public String faultWhy() { return faultWhy; }

    public Config config() { return c; }

    /**
     * @param value POSITION: target angle, deg (+ left); MANUAL_VELOCITY: deg/s; HOLD: ignored
     */
    public Output update(Mode mode, double value, TurretMeasurement m, double dt) { return update(mode, value, 0, m, dt); }

    /**
     * @param targetRateDegPerSec POSITION only: how fast the target angle is moving right now (deg/s, + left), e.g.
     *                            minus the chassis yaw rate plus the translation term. 0 if unknown.
     */
    public Output update(Mode mode, double value, double targetRateDegPerSec, TurretMeasurement m, double dt) {
        Output o = new Output();
        dt = Math.max(1e-3, Math.min(0.1, dt));
        if (stopped) { profPos = Double.NaN; integral = 0; o.status = "EMERGENCY STOP"; return o; }
        if (stallFault) { o.fault = true; o.status = "STALLED: output off (driver 2 Share twice to retry)"; return o; }
        if (m == null || !m.usable()) {
            profPos = Double.NaN;
            integral = 0;
            o.fault = true;
            o.status = "NO TRUSTED ANGLE: turret stopped (" + (m == null ? "no feedback" : m.fault) + ")";
            return o;
        }
        double x = m.angleDeg, v = m.velocityDegPerSec;
        double unc = Double.isFinite(m.uncertaintyDeg) ? m.uncertaintyDeg : 1;
        if (Double.isNaN(profPos)) { profPos = clampSoft(x); profVel = 0; lastProfVel = 0; }
        double rate = mode == Mode.POSITION && Double.isFinite(targetRateDegPerSec) ? clamp(targetRateDegPerSec, -c.maxVelDegPerSec, c.maxVelDegPerSec) : 0;

        double target;
        switch (mode) {
            case POSITION: target = Double.isFinite(value) ? value : profPos; break;
            case MANUAL_VELOCITY: {
                double w = Double.isFinite(value) ? clamp(value, -c.maxVelDegPerSec, c.maxVelDegPerSec) : 0;
                // Lead the profile a short way in the stick's direction; it stops as soon as the stick is released.
                target = w == 0 ? profPos : profPos + w * 0.25;
                break;
            }
            default: target = profPos; break;
        }
        target = clampSoft(target);
        o.atLimit = target <= c.softMinDeg + 0.01 || target >= c.softMaxDeg - 0.01;
        if (o.atLimit) rate = 0;   // a clamped target does not move

        // The profile rides along with the moving target, then closes the remaining gap with a trapezoid.
        profPos = clampSoft(profPos + rate * dt);
        double err = target - profPos;
        double rel = profVel - rate;   // profile speed relative to the target
        double stopDist = rel * rel / (2 * c.maxAccelDegPerSec2);
        double wantRel;
        if (Math.abs(err) <= stopDist && Math.signum(err) == Math.signum(rel)) wantRel = 0;   // brake into the target
        else wantRel = Math.signum(err) * c.maxVelDegPerSec;
        double want = clamp(rate + wantRel, -c.maxVelDegPerSec, c.maxVelDegPerSec);
        // Stopping-distance soft limit, with the measured braking (profile side).
        double maxUp = Math.sqrt(Math.max(0, 2 * c.brakeDegPerSec2 * (c.softMaxDeg - profPos)));
        double maxDown = Math.sqrt(Math.max(0, 2 * c.brakeDegPerSec2 * (profPos - c.softMinDeg)));
        want = Math.max(-maxDown, Math.min(maxUp, want));
        double dv = want - profVel, maxDv = c.maxAccelDegPerSec2 * dt;
        profVel += clamp(dv, -maxDv, maxDv);
        double next = profPos + (profVel - rate) * dt;
        if ((next - target) * (profPos - target) <= 0 && Math.abs(profVel - rate) <= c.maxAccelDegPerSec2 * dt * 2) { next = target; profVel = rate; }
        profPos = clampSoft(next);
        double accel = (profVel - lastProfVel) / dt;
        lastProfVel = profVel;
        o.profiledDeg = profPos;

        double e = profPos - x;
        boolean inBand = Math.abs(target - x) <= c.holdBandDeg;
        double kp = inBand ? c.kP * c.holdGainScale : c.kP;
        // Bounded integral, only near the target and never while saturated or at a limit (anti-windup).
        if (c.kI > 0 && Math.abs(e) < 5 && !o.atLimit) integral = clamp(integral + c.kI * e * dt, -c.iLimit, c.iLimit);
        else if (c.kI <= 0) integral = 0;
        double power = kp * e + c.kV * profVel + c.kA * accel - c.kD * (v - rate) + integral;
        o.onTarget = inBand && Math.abs(v - rate) < 10;
        if (Math.abs(e) > c.holdBandDeg && power != 0) power += Math.signum(power) * c.kS(Math.signum(power));
        power += c.neutral;

        // Outside a soft limit: only allow power back toward the inside.
        if (x > c.softMaxDeg + 1 && power > c.neutral) power = c.neutral;
        if (x < c.softMinDeg - 1 && power < c.neutral) power = c.neutral;
        // Measured stopping check: where would the turret itself stop from here (with the measured braking)?
        double coast = v * Math.abs(v) / (2 * c.brakeDegPerSec2);
        double margin = unc + c.stopMarginDeg;
        if (v > 0 && x + coast + margin > c.softMaxDeg && power > c.neutral - c.maxBrakePower) {
            double over = x + coast + margin - c.softMaxDeg;
            power = Math.min(power, c.neutral - Math.min(c.maxBrakePower, 0.02 * over + c.kS(-1)));
            o.braking = true;
        } else if (v < 0 && x + coast - margin < c.softMinDeg && power < c.neutral + c.maxBrakePower) {
            double over = c.softMinDeg - (x + coast - margin);
            power = Math.max(power, c.neutral + Math.min(c.maxBrakePower, 0.02 * over + c.kS(1)));
            o.braking = true;
        }
        if (o.braking) integral = 0;
        // FINAL bound, after neutral and friction compensation.
        power = clamp(power, -c.maxPower, c.maxPower);

        // Stall: pushing hard, not moving.
        if (Math.abs(power - c.neutral) >= c.stallPower && Math.abs(v) < c.stallMinDegPerSec) {
            if (Double.isNaN(stallSince)) stallSince = m.timeSec;
            if (m.timeSec - stallSince >= c.stallSec) {
                stallFault = true;
                faultWhy = String.format(Locale.US, "stalled at %.1f deg", x);
                o.fault = true; o.onTarget = false; o.status = "STALLED"; return o;
            }
        } else stallSince = Double.NaN;

        o.power = power;
        o.status = String.format(Locale.US, "%s -> %.1f deg (at %.1f)%s%s", mode, target, x, o.atLimit ? " AT LIMIT" : "", o.braking ? " BRAKING" : "");
        return o;
    }

    private double clampSoft(double a) { return clamp(a, c.softMinDeg, c.softMaxDeg); }

    private static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }
}
