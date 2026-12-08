package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.ProfileComparison;
import org.firstinspires.ftc.teamcode.turret.feedback.TurretMeasurement;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Phase 3 R10: supervised, bounded system identification for the CR turret (Setup 4c). Pure logic: each loop it gets
 * the measurement and returns a power; the OpMode applies it (and the e-stop always wins there).
 *
 * <p>Sequence, both directions, never outside the safe window [min + margin, max - margin]:
 * <ol>
 *   <li>Reposition (production controller, low power) to the start of the run.</li>
 *   <li>BREAKAWAY: power ramps slowly from neutral until the turret really moves - kS per direction.</li>
 *   <li>SPEED steps at increasing power - steady speed per power (kV), time constant (kA), first-motion lag.</li>
 *   <li>COAST after each step - measured stopping distance and deceleration (conservative braking figure).</li>
 * </ol>
 * Then {@link #fit()} builds a CANDIDATE controller config, and validation trials (production controller, small and
 * large steps both ways) for BASELINE and CANDIDATE feed {@link ProfileComparison}. Nothing is saved here.
 * Any unusable measurement, any position outside the window, or a step that cannot stop in the room left = ABORT.
 */
public final class TurretSystemId {
    public enum Phase { REPOSITION, BREAKAWAY, STEP, COAST, VALIDATE, DONE, ABORTED }

    public static final class Config {
        public double windowMarginDeg = 10;
        public double breakawayRampPerSec = 0.12, breakawayMovingDegPerSec = 2, breakawayMaxPower = 0.5;
        public double[] stepPowers = {0.15, 0.25, 0.35, 0.5};
        public double stepMaxSec = 1.2;
        /** Assumed deceleration before it has been measured, deg/s^2 (conservative). */
        public double assumedDecel = 500;
        public double repositionMaxPower = 0.3;
        public int validationTrials = 10;
        public double trialTimeoutSec = 2.0, settleBandDeg = 1.0, settleHoldSec = 0.3;
    }

    /** Measured capability (what the turret really did). */
    public static final class Fit {
        public double kSLeft = Double.NaN, kSRight = Double.NaN, kV = Double.NaN, kA = Double.NaN;
        public double maxVelMeasured, decelMeasured = Double.NaN, lagSec = Double.NaN, stopDistAtMaxDeg = Double.NaN;
        public int points;
        public boolean usable() { return Double.isFinite(kSLeft) && Double.isFinite(kSRight) && Double.isFinite(kV) && kV > 0 && points >= 4 && Double.isFinite(decelMeasured); }
        public String describe() {
            return String.format(Locale.US, "kS L %.3f R %.3f, kV %.5f, kA %.6f, vmax %.0f deg/s, decel %.0f deg/s2, lag %.0f ms, stop %.1f deg, %d pts",
                    kSLeft, kSRight, kV, kA, maxVelMeasured, decelMeasured, lagSec * 1000, stopDistAtMaxDeg, points);
        }
    }

    private final Config c;
    private final CrTurretController.Config base;
    private final double lo, hi;
    private Phase phase = Phase.REPOSITION;
    private int dir = 1, stepIdx;
    private double phaseStart = Double.NaN, ramp, moveSince = Double.NaN, firstMotion = Double.NaN;
    private double stepStartAngle, coastStartAngle, coastStartVel, lastVel, tauAt = Double.NaN, steadyVel;
    private final List<double[]> speedPoints = new ArrayList<double[]>();   // {dir, power-above-neutral, velocity}
    private final List<Double> lags = new ArrayList<Double>(), decels = new ArrayList<Double>(), taus = new ArrayList<Double>();
    private final Fit fit = new Fit();
    private double boost, rampAtMove;
    private String status = "";

    public TurretSystemId(Config c, CrTurretController.Config baseline) {
        this.c = c;
        this.base = baseline;
        lo = baseline.softMinDeg + c.windowMarginDeg;
        hi = baseline.softMaxDeg - c.windowMarginDeg;
        if (!(hi - lo > 40)) throw new IllegalArgumentException("safe window too small for system ID: measure the limits first (Setup 4b)");
    }

    public Phase phase() { return phase; }

    public String status() { return status; }

    public Fit result() { return fit; }

    /** Stop now (operator, e-stop or OpMode end). */
    public void abort(String why) { phase = Phase.ABORTED; status = "ABORTED: " + why; }

    /** @return power to apply (neutral when not moving) */
    public double update(TurretMeasurement m, double now, double dt) {
        if (phase == Phase.DONE || phase == Phase.ABORTED) return base.neutral;
        if (m == null || !m.usable()) { abort("feedback not usable: " + (m == null ? "none" : m.fault)); return base.neutral; }
        double a = m.angleDeg, v = m.velocityDegPerSec;
        if (a < base.softMinDeg + 2 || a > base.softMaxDeg - 2) { abort(String.format(Locale.US, "turret at %.1f deg is outside the safe window", a)); return base.neutral; }
        if (Double.isNaN(phaseStart)) phaseStart = now;
        double t = now - phaseStart;
        double start = dir > 0 ? lo : hi;
        switch (phase) {
            case REPOSITION: {
                // Own low-power mover: P on the error plus a friction boost that grows while stuck (the baseline kS may
                // be wrong - that is why we are here). Bounded by repositionMaxPower.
                double err = start - a;
                if (Math.abs(v) < 2 && Math.abs(err) > 1.5) boost = Math.min(c.repositionMaxPower, boost + 0.15 * dt); else if (Math.abs(v) > 6) boost = Math.max(0, boost - 0.3 * dt);
                double mag = Math.min(c.repositionMaxPower, boost + 0.01 * Math.abs(err)) ;
                double damp = -0.0015 * v;
                double pw = Math.abs(err) <= 1.5 ? damp : Math.signum(err) * mag + damp;
                pw = Math.max(-c.repositionMaxPower, Math.min(c.repositionMaxPower, pw));
                status = String.format(Locale.US, "moving to %.0f deg to start %s run", start, dir > 0 ? "LEFT" : "RIGHT");
                if (t > 10) { abort(Math.abs(v) < 2 ? "no motion reaching the start position at " + String.format(Locale.US, "%.2f", c.repositionMaxPower) + " power: jammed, wrong sign or servo off?" : "could not reach the start position in 10 s"); return base.neutral; }
                if (Math.abs(err) < 1.5 && Math.abs(v) < 3 && t > 0.3) { boost = 0; next(!breakawayDone() ? Phase.BREAKAWAY : Phase.STEP, now); return base.neutral; }
                return base.neutral + pw;
            }
            case BREAKAWAY: {
                ramp = c.breakawayRampPerSec * t;
                if (ramp > c.breakawayMaxPower) { abort(String.format(Locale.US, "no motion up to %.2f power %s: jammed or wrong sign", c.breakawayMaxPower, dir > 0 ? "left" : "right")); return base.neutral; }
                status = String.format(Locale.US, "breakaway %s: %.3f", dir > 0 ? "LEFT" : "RIGHT", ramp);
                if (Math.abs(v) > c.breakawayMovingDegPerSec && Math.signum(v) == dir) {
                    if (Double.isNaN(moveSince)) { moveSince = now; rampAtMove = ramp; }
                    if (now - moveSince > 0.1) {
                        // Breakaway = the power when it first moved, less what the ramp added while speed built up.
                        double k = Math.max(0, rampAtMove - c.breakawayRampPerSec * 0.03);
                        if (dir > 0) fit.kSLeft = k; else fit.kSRight = k;
                        ramp = 0;
                        next(Phase.REPOSITION, now);
                        return base.neutral;
                    }
                } else moveSince = Double.NaN;
                if (Math.abs(a - start) > 25) { abort("breakaway ran 25 deg without settling: feedback sign?"); return base.neutral; }
                return base.neutral + dir * ramp;
            }
            case STEP: {
                double p = c.stepPowers[stepIdx];
                if (t < 1e-9) { stepStartAngle = a; firstMotion = Double.NaN; tauAt = Double.NaN; lastVel = 0; steadyVel = 0; }
                if (Double.isNaN(firstMotion) && Math.abs(v) > 3 && Math.signum(v) == dir) firstMotion = t;
                // Room to stop: remaining travel must exceed the stopping distance (assumed until measured).
                double decel = decels.isEmpty() ? c.assumedDecel : Math.min(c.assumedDecel * 3, min(decels));
                double room = dir > 0 ? hi - a : a - lo;
                double stop = v * v / (2 * decel) + Math.abs(v) * 0.05 + 2;
                double accel = dt > 1e-3 ? (v - lastVel) / dt : 0;
                lastVel = v;
                steadyVel = Math.max(steadyVel, Math.abs(v));
                boolean steady = t > 0.25 && Math.abs(accel) < 60;
                if (Double.isNaN(tauAt) && Double.isFinite(firstMotion) && t > firstMotion) {
                    // first-order time constant guess: 63% of the speed seen so far once it stops growing
                    if (steady) tauAt = t - firstMotion;
                }
                status = String.format(Locale.US, "step %s power %.2f: %.0f deg/s, room %.0f deg", dir > 0 ? "LEFT" : "RIGHT", p, v, room);
                if (room <= stop || t > c.stepMaxSec || steady && t > 0.5) {
                    if (Math.abs(v) > 3) {
                        speedPoints.add(new double[]{dir, p, Math.abs(v)});
                        if (Double.isFinite(firstMotion)) lags.add(firstMotion);
                        if (Double.isFinite(tauAt)) taus.add(tauAt * 0.5);
                    }
                    coastStartAngle = a; coastStartVel = Math.abs(v);
                    next(Phase.COAST, now);
                    return base.neutral;
                }
                return base.neutral + dir * p;
            }
            case COAST: {
                status = "coasting to measure stopping";
                if (Math.abs(v) < 3 && t > 0.1 || t > 1.5) {
                    double dist = Math.abs(a - coastStartAngle);
                    if (coastStartVel > 20 && dist > 0.5) {
                        decels.add(coastStartVel * coastStartVel / (2 * dist));
                        if (coastStartVel >= fit.maxVelMeasured) { fit.maxVelMeasured = coastStartVel; fit.stopDistAtMaxDeg = dist; }
                    }
                    stepIdx++;
                    if (stepIdx >= c.stepPowers.length) {
                        stepIdx = 0;
                        if (dir > 0) { dir = -1; next(Phase.REPOSITION, now); }
                        else { computeFit(); next(Phase.DONE, now); status = fit.usable() ? "MEASURED: " + fit.describe() : "measurement incomplete: " + fit.describe(); }
                    } else next(Phase.REPOSITION, now);
                }
                return base.neutral;
            }
            default:
                return base.neutral;
        }
    }

    private boolean breakawayDone() { return dir > 0 ? Double.isFinite(fit.kSLeft) : Double.isFinite(fit.kSRight); }

    private void next(Phase p, double now) {
        phase = p; phaseStart = now; moveSince = Double.NaN;
    }

    private void computeFit() {
        // kV: least squares through the origin of (power - kS_dir) against speed.
        double sxy = 0, sxx = 0;
        for (double[] q : speedPoints) {
            double ks = q[0] > 0 ? fit.kSLeft : fit.kSRight;
            if (!Double.isFinite(ks)) continue;
            double x = q[2], y = q[1] - ks;
            if (y <= 0) continue;
            sxx += x * x; sxy += x * y;
            fit.points++;
        }
        fit.kV = sxx > 0 ? sxy / sxx : Double.NaN;
        fit.decelMeasured = decels.isEmpty() ? Double.NaN : min(decels);
        fit.lagSec = lags.isEmpty() ? Double.NaN : mean(lags);
        double tau = taus.isEmpty() ? Double.NaN : mean(taus);
        fit.kA = Double.isFinite(fit.kV) && Double.isFinite(tau) ? fit.kV * tau : Double.NaN;
    }

    /**
     * Candidate controller from the measurement. Conservative: speed/accel limits at 80% of what was measured, braking
     * from the measured (coast) deceleration, damping and P kept from the baseline (validated in trials).
     */
    public CrTurretController.Config candidate() {
        CrTurretController.Config k = copy(base);
        if (!fit.usable()) return k;
        k.kSLeft = fit.kSLeft; k.kSRight = fit.kSRight;
        k.kS = Math.min(fit.kSLeft, fit.kSRight);
        k.kV = fit.kV;
        if (Double.isFinite(fit.kA)) k.kA = Math.max(0, fit.kA);
        k.maxVelDegPerSec = Math.max(30, Math.min(base.maxVelDegPerSec * 2, 0.8 * fit.maxVelMeasured));
        k.brakeDegPerSec2 = Math.max(100, fit.decelMeasured);
        k.maxAccelDegPerSec2 = Math.max(200, Math.min(k.maxAccelDegPerSec2, 0.8 * fit.decelMeasured * 1.5));
        return k;
    }

    // ------------------------------------------------------------------ validation trials
    /** Production-controller step trials for one config: targets alternate sides, small and large steps. */
    public static final class Validation {
        private final CrTurretController ctl;
        private final double[] targets;
        private final Config c;
        private int i;
        private double since = Double.NaN, inBandSince = Double.NaN, overshoot, startAngle = Double.NaN;
        public final List<ProfileComparison.Trial> trials = new ArrayList<ProfileComparison.Trial>();

        public Validation(Config c, CrTurretController.Config k) {
            this.c = c;
            ctl = new CrTurretController(k);
            double lo = k.softMinDeg + c.windowMarginDeg, hi = k.softMaxDeg - c.windowMarginDeg;
            double[] pattern = {0, 0.25, -0.25, 0.8, -0.8, 0, 0.1, -0.1, 0.5, 0};
            targets = new double[c.validationTrials];
            for (int j = 0; j < targets.length; j++) { double f = pattern[j % pattern.length]; targets[j] = f >= 0 ? f * hi : -f * lo; }
        }

        public boolean done() { return i >= targets.length; }

        public double target() { return done() ? 0 : targets[i]; }

        public double update(TurretMeasurement m, double now, double dt) {
            if (done()) return ctl.config().neutral;
            if (Double.isNaN(since)) { since = now; overshoot = 0; inBandSince = Double.NaN; startAngle = m.usable() ? m.angleDeg : 0; }
            double tgt = targets[i];
            CrTurretController.Output o = ctl.update(CrTurretController.Mode.POSITION, tgt, m, dt);
            boolean fault = o.fault || !m.usable();
            double err = m.usable() ? m.angleDeg - tgt : Double.NaN;
            double dirn = Math.signum(tgt - startAngle);
            if (m.usable() && dirn != 0) overshoot = Math.max(overshoot, dirn * err);
            if (m.usable() && Math.abs(err) <= c.settleBandDeg) { if (Double.isNaN(inBandSince)) inBandSince = now; } else inBandSince = Double.NaN;
            boolean settled = Double.isFinite(inBandSince) && now - inBandSince >= c.settleHoldSec;
            if (fault || settled || now - since > c.trialTimeoutSec) {
                trials.add(new ProfileComparison.Trial(Double.isFinite(err) ? err : 99, overshoot, settled ? inBandSince - since : c.trialTimeoutSec, fault || !settled));
                i++; since = Double.NaN;
                if (fault) return ctl.config().neutral;
            }
            return o.power;
        }
    }

    // ------------------------------------------------------------------ helpers
    static CrTurretController.Config slow(CrTurretController.Config b, double maxPower) {
        CrTurretController.Config k = copy(b);
        k.maxPower = Math.min(b.maxPower, maxPower);
        k.maxBrakePower = Math.min(k.maxBrakePower, k.maxPower);
        k.maxVelDegPerSec = Math.min(b.maxVelDegPerSec, 90);
        return k;
    }

    public static CrTurretController.Config copy(CrTurretController.Config b) {
        CrTurretController.Config k = new CrTurretController.Config();
        k.softMinDeg = b.softMinDeg; k.softMaxDeg = b.softMaxDeg; k.kP = b.kP; k.kV = b.kV; k.kD = b.kD; k.kA = b.kA; k.kI = b.kI; k.iLimit = b.iLimit;
        k.kS = b.kS; k.neutral = b.neutral; k.kSLeft = b.kSLeft; k.kSRight = b.kSRight; k.holdGainScale = b.holdGainScale; k.maxPower = b.maxPower;
        k.maxVelDegPerSec = b.maxVelDegPerSec; k.maxAccelDegPerSec2 = b.maxAccelDegPerSec2; k.brakeDegPerSec2 = b.brakeDegPerSec2; k.holdBandDeg = b.holdBandDeg;
        k.stallPower = b.stallPower; k.stallMinDegPerSec = b.stallMinDegPerSec; k.stallSec = b.stallSec; k.stopMarginDeg = b.stopMarginDeg; k.maxBrakePower = b.maxBrakePower;
        return k;
    }

    private static double min(List<Double> l) { double m = Double.POSITIVE_INFINITY; for (double d : l) m = Math.min(m, d); return m; }

    private static double mean(List<Double> l) { double s = 0; for (double d : l) s += d; return s / l.size(); }
}
