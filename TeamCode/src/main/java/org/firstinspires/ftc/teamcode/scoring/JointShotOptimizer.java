package org.firstinspires.ftc.teamcode.scoring;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;

import java.util.Locale;

/**
 * Phase 3 R13: the ONE place that decides yaw lead + hood + RPM (+ when it can be ready) for BIOBUZZ Match and the
 * autos. It consolidates the competition {@link ShotTable} (validated stationary shots), the {@link MovingShot}
 * kinematics (muzzle velocity inherited from translation and chassis/turret rotation) and the Setup 8
 * {@link ShotSurface} (forgiveness from labelled trials).
 *
 * <p>Per call (bounded: at most {@link Config#maxIterations} x {@link #CANDIDATES} evaluations, no allocation-heavy
 * search):
 * <ol>
 *   <li>Effective distance: start from the measured one; with motion, the virtual target from MovingShot using the
 *       candidate's flight time; iterate until it converges (else: stationary only).</li>
 *   <li>Candidates around the table value (and on the Setup 8 fit line when one is usable): rpm x hood grid.</li>
 *   <li>Each candidate must lie inside the tested envelope (no extrapolation). Ranked by: forgiveness (worst made
 *       fraction over the tolerance box, when the surface has data), then time to be ready (rpm slew, hood travel),
 *       then staying near the current rpm. Without surface data only the table value itself is used.</li>
 * </ol>
 * Engineering confidence only: no probability is claimed. Out of envelope, not converged or unvalidated motion =
 * {@link Plan#allowed} false with the reason; the stationary table value is still returned for MANUAL shots.
 */
public final class JointShotOptimizer {
    public enum Source { TABLE, SURFACE, BENCH_FALLBACK, NONE }

    public static final class Config {
        public final MovingShot.Config moving = new MovingShot.Config();
        /** Allowed distance past the measured table ends, inches (beyond = out of envelope). */
        public double envelopeMarginIn = 6;
        /** Flywheel slew, rpm/s, and full hood travel time, s (measure; conservative defaults). */
        public double rpmSlewPerSec = 2000, hoodFullTravelSec = 0.6;
        /** Candidate grid steps. */
        public double rpmStepFraction = 0.03, hoodStep = 0.02;
        public int maxIterations = 4;
        public double convergeIn = 0.5;
        /** Minimum forgiveness for a SURFACE candidate to beat the table value. */
        public double minReliability = 0.6;
        /** Prefer the current rpm when two candidates are this close in forgiveness. */
        public double reliabilityTie = 0.05;
        /** Feature flag: use Setup 8 surface candidates (off until the team has trials). */
        public boolean useSurface = true;
        /**
         * R15 moving-shot envelope, validated step by step (stationary -> slow strafe -> slow longitudinal -> rotation
         * -> combined). Per-axis maxima in in/s (NaN = the overall MovingShot limit); combined motion (both axes above
         * 2 in/s, or translation with rotation) only once validated.
         */
        public double maxStrafeInPerSec = Double.NaN, maxLongitudinalInPerSec = Double.NaN;
        public boolean combinedValidated;
        /**
         * Conservative miss region for moving shots: speed x (release jitter + flight uncertainty) plus distance x
         * bearing uncertainty plus measured dispersion must stay under maxMissIn (opening half-width minus the ball
         * radius, measured). Jitter / uncertainty defaults are PLACEHOLDERS until the shot log measures them.
         */
        public double releaseJitterSec = 0.03, flightUncertaintyFraction = 0.10, dispersionIn = 0, maxMissIn = 3.0;
        /** Early (predictive) feed before conventional readiness: OFF until validated (R15). */
        public boolean predictiveRelease;
        /**
         * Moving shots M1/M2: when ON, a moving shot aims at the virtual target using the MEASURED flight-time table
         * ({@link VirtualTargetSolver}). OFF (default) = the Phase 3 behaviour, unchanged.
         */
        public boolean virtualTarget;
        public FlightTimeTable flights = new FlightTimeTable();
        public final VirtualTargetSolver.Config vt = new VirtualTargetSolver.Config();
    }

    public static final class Request {
        public BallType type = BallType.POLLEN;
        /** Horizontal pivot-to-opening distance, inches; NaN = unknown. */
        public double rangeIn = Double.NaN;
        public double turretDeg = Double.NaN, turretVelDegPerSec;
        public double vForward, vLeft, yawRateDegPerSec;
        public double pivotForwardIn, pivotLeftIn;
        public double currentRpm = Double.NaN, currentHood = Double.NaN;
        /**
         * The shot table / surface are indexed by the camera's tag range; kinematics use the pivot distance. Table
         * distance = pivot distance x this (Match passes tagRange / horizontalIn). 1 = same quantity.
         */
        public double tableScale = 1;
        /** Target bearing 1-sigma, deg (vision / world model), NaN = unknown (moving shots then need a fresh frame). */
        public double bearingSigmaDeg = Double.NaN;
        /** Multiplicative rpm trim (driver / per-distance trim), 1 = none. */
        public double rpmScale = 1;
        /** Turret angle (deg, + left) that points at the real aim point; NaN = use turretDeg. Virtual-target shots only. */
        public double targetBearingDeg = Double.NaN;
    }

    public static final class Plan {
        public boolean allowed;
        public String why = "";
        public double rpm = Double.NaN, hood = Double.NaN, aimLeftDeg, effectiveRangeIn = Double.NaN, flightSec = Double.NaN, readySec = Double.NaN;
        public double reliability = Double.NaN;
        public Source source = Source.NONE;
        public boolean moving, inEnvelope;
        public int evaluations;
        /** Conservative miss radius at the opening for a moving shot, inches (engineering estimate, not a probability). */
        public double missRadiusIn = Double.NaN;
        public String describe() {
            return String.format(Locale.US, "%s %.0f rpm hood %.3f lead %+.1f eff %.0f in ready %.2fs%s%s", source, rpm, hood, aimLeftDeg, effectiveRangeIn, readySec,
                    Double.isFinite(reliability) ? String.format(Locale.US, " forgiving %.2f", reliability) : "", allowed ? "" : " BLOCKED: " + why);
        }
    }

    public static final int CANDIDATES = 25;

    private final Config c;
    private ShotTable table;
    private ShotSurface surface;
    private double benchPollenRpm = Double.NaN, benchNectarRpm = Double.NaN, benchHood = Double.NaN;

    public JointShotOptimizer(Config c, ShotTable table, ShotSurface surface) {
        this.c = c;
        this.table = table == null ? new ShotTable() : table;
        this.surface = surface == null ? new ShotSurface() : surface;
    }

    public Config config() { return c; }

    /** Dec 5 bench values, used (and labelled) when no shot table exists for the ball. Stationary only. */
    public void benchFallback(double pollenRpm, double nectarRpm, double hood) { benchPollenRpm = pollenRpm; benchNectarRpm = nectarRpm; benchHood = hood; }

    public void setTable(ShotTable t) { table = t == null ? new ShotTable() : t; }

    public void setSurface(ShotSurface s) { surface = s == null ? new ShotSurface() : s; }

    public Plan plan(Request q) {
        Plan p = new Plan();
        double speed = Math.hypot(q.vForward, q.vLeft);
        p.moving = speed >= 1 || Math.abs(q.yawRateDegPerSec) >= 5;
        if (!Double.isFinite(q.rangeIn) || q.rangeIn <= 1) { fallback(p, q, Double.NaN); p.allowed = false; p.why = "no distance to the target"; return p; }

        if (p.moving) {
            String gate = motionGate(q);
            if (!gate.isEmpty()) { fallback(p, q, q.rangeIn * scale(q)); p.allowed = false; p.why = gate; return p; }
        }
        // Under 3 in/s and 10 deg/s the Phase 3 path decides (as before), so a slow drift never changes a stationary shot.
        if (p.moving && c.virtualTarget && (speed >= 3 || Math.abs(q.yawRateDegPerSec) >= 10)) return planVirtual(q, p);
        // Stationary envelope of the table for this ball.
        double[] env = envelope(q.type);
        double eff = q.rangeIn, lead = 0;
        double[] best = null;
        boolean converged = false;
        for (int it = 0; it < c.maxIterations; it++) {
            best = choose(q, eff * scale(q), p);
            if (best == null) break;
            if (!p.moving) { converged = true; break; }
            // Flight time for this candidate: measured (Setup 8) or from the calibrated average ball speed.
            double flight = surface.flightSec(q.type, eff * scale(q));
            MovingShot.Config mc = copy(c.moving);
            if (Double.isFinite(flight) && flight > 0) mc.ballSpeedInPerSec = eff / flight;
            MovingShot.Result mv = MovingShot.solve(mc, q.vForward, q.vLeft, q.yawRateDegPerSec, q.turretDeg, q.turretVelDegPerSec, q.rangeIn, q.pivotForwardIn, q.pivotLeftIn);
            if (!mv.allowed) { p.why = mv.why; break; }
            lead = mv.aimLeftDeg;
            p.flightSec = Double.isFinite(flight) ? flight : mc.ballSpeedInPerSec > 0 ? mv.distanceIn / mc.ballSpeedInPerSec : Double.NaN;
            double next = Double.isFinite(mv.distanceIn) ? mv.distanceIn : eff;
            if (Math.abs(next - eff) < c.convergeIn) { eff = next; best = choose(q, eff * scale(q), p); converged = best != null; break; }
            eff = next;
        }
        p.effectiveRangeIn = eff * scale(q);
        p.aimLeftDeg = lead;
        p.inEnvelope = env != null && p.effectiveRangeIn >= env[0] - c.envelopeMarginIn && p.effectiveRangeIn <= env[1] + c.envelopeMarginIn;
        if (best == null || !converged) {
            fallback(p, q, q.rangeIn * scale(q));
            p.aimLeftDeg = 0;
            p.allowed = false;
            if (p.why.isEmpty()) p.why = best == null ? "no shot settings for " + q.type : "moving-shot solution did not converge: stop to shoot";
            return p;
        }
        p.rpm = best[0] * q.rpmScale; p.hood = best[1]; p.reliability = best[2];
        p.source = best[3] > 0 ? Source.SURFACE : env == null ? Source.BENCH_FALLBACK : Source.TABLE;
        p.readySec = readySec(q, p.rpm, p.hood);
        if (env == null && p.source == Source.BENCH_FALLBACK) {
            p.allowed = !p.moving;
            p.why = p.moving ? "no shot map for " + q.type + ": stationary bench values only" : "";
        } else if (!p.inEnvelope) {
            p.allowed = false;
            p.why = String.format(Locale.US, "%.0f in is outside the measured shots (%.0f-%.0f in)", p.effectiveRangeIn, env[0], env[1]);
        } else p.allowed = true;
        if (p.allowed && p.moving) {
            double v = Math.hypot(q.vForward, q.vLeft);
            double flight = Double.isFinite(p.flightSec) ? p.flightSec : 0;
            double timing = v * (c.releaseJitterSec + c.flightUncertaintyFraction * flight);
            double bearing = Double.isFinite(q.bearingSigmaDeg) ? q.rangeIn * Math.tan(Math.toRadians(q.bearingSigmaDeg)) : 0;
            p.missRadiusIn = Math.sqrt(timing * timing + bearing * bearing) + c.dispersionIn;
            if (p.missRadiusIn > c.maxMissIn) {
                p.allowed = false;
                p.why = String.format(Locale.US, "moving shot too uncertain (%.1f in > %.1f): slow down", p.missRadiusIn, c.maxMissIn);
            }
        }
        if (!p.allowed) p.aimLeftDeg = p.moving ? lead : 0;
        return p;
    }

    /**
     * M1: the moving shot aimed at the virtual target with the measured flight times. Same envelope, settings choice and
     * conservative miss check as the Phase 3 path; only the lead / effective distance come from {@link VirtualTargetSolver}.
     */
    private Plan planVirtual(final Request q, Plan p) {
        final BallType type = q.type;
        VirtualTargetSolver.Config vc = c.vt;
        vc.releaseDelaySec = c.moving.releaseDelaySec; vc.muzzleForwardIn = c.moving.muzzleForwardIn; vc.scale = c.moving.scale;
        VirtualTargetSolver.Result v = VirtualTargetSolver.solve(vc, new VirtualTargetSolver.FlightTime() {
            @Override public double sec(double d) {
                double f = c.flights == null ? Double.NaN : c.flights.flightSec(type, d);
                return Double.isFinite(f) ? f : surface.flightSec(type, d);
            }
        }, q.targetBearingDeg, q.turretDeg, q.rangeIn, scale(q), q.vForward, q.vLeft, q.yawRateDegPerSec, q.turretVelDegPerSec, q.pivotForwardIn, q.pivotLeftIn);
        if (!v.ok) { fallback(p, q, q.rangeIn * scale(q)); p.aimLeftDeg = 0; p.allowed = false; p.why = v.why; return p; }
        double[] env = envelope(q.type);
        p.effectiveRangeIn = v.effectiveIn * scale(q);
        p.aimLeftDeg = v.aimLeftDeg;
        p.flightSec = v.flightSec;
        double[] best = choose(q, p.effectiveRangeIn, p);
        p.inEnvelope = env != null && p.effectiveRangeIn >= env[0] - c.envelopeMarginIn && p.effectiveRangeIn <= env[1] + c.envelopeMarginIn;
        if (best == null || env == null) {
            fallback(p, q, q.rangeIn * scale(q));
            p.aimLeftDeg = 0; p.allowed = false;
            p.why = best == null ? "no shot settings for " + q.type : "no shot map for " + q.type + ": moving shots need Setup 3";
            return p;
        }
        p.rpm = best[0] * q.rpmScale; p.hood = best[1]; p.reliability = best[2];
        p.source = best[3] > 0 ? Source.SURFACE : Source.TABLE;
        p.readySec = readySec(q, p.rpm, p.hood);
        if (!p.inEnvelope) {
            p.allowed = false;
            p.why = String.format(Locale.US, "%.0f in is outside the measured shots (%.0f-%.0f in)", p.effectiveRangeIn, env[0], env[1]);
            return p;
        }
        double speed = Math.hypot(q.vForward, q.vLeft);
        double timing = speed * (c.releaseJitterSec + c.flightUncertaintyFraction * v.flightSec);
        double bearing = Double.isFinite(q.bearingSigmaDeg) ? q.rangeIn * Math.tan(Math.toRadians(q.bearingSigmaDeg)) : 0;
        p.missRadiusIn = Math.sqrt(timing * timing + bearing * bearing) + c.dispersionIn;
        p.allowed = p.missRadiusIn <= c.maxMissIn;
        if (!p.allowed) p.why = String.format(Locale.US, "moving shot too uncertain (%.1f in > %.1f): slow down", p.missRadiusIn, c.maxMissIn);
        return p;
    }

    /** "" if this motion is inside the validated envelope, else why not. */
    String motionGate(Request q) {
        double strafe = Math.abs(q.vLeft), along = Math.abs(q.vForward), yaw = Math.abs(q.yawRateDegPerSec);
        double maxS = Double.isFinite(c.maxStrafeInPerSec) ? c.maxStrafeInPerSec : c.moving.maxValidatedSpeedInPerSec;
        double maxL = Double.isFinite(c.maxLongitudinalInPerSec) ? c.maxLongitudinalInPerSec : c.moving.maxValidatedSpeedInPerSec;
        if (strafe > maxS) return String.format(Locale.US, "strafing %.0f in/s: validated up to %.0f", strafe, maxS);
        if (along > maxL) return String.format(Locale.US, "driving %.0f in/s toward/away: validated up to %.0f", along, maxL);
        boolean combined = strafe > 2 && along > 2 || (strafe > 2 || along > 2) && yaw > 10;
        if (combined && !c.combinedValidated) return "combined motion not validated yet: move along one direction or stop";
        return "";
    }

    /** {rpm, hood, reliability, fromSurface(0/1)} or null. Also counts evaluations into p. */
    private double[] choose(Request q, double range, Plan p) {
        double[] base = table.at(q.type, range);
        boolean bench = false;
        if (base == null) {
            double r = q.type == BallType.NECTAR ? benchNectarRpm : benchPollenRpm;
            if (!(r > 0) || !Double.isFinite(benchHood)) return null;
            base = new double[]{r, benchHood};
            bench = true;
        }
        double[] best = {base[0], base[1], Double.NaN, 0};
        if (bench || !c.useSurface || surface.count(q.type) == 0) return best;
        double baseRel = surface.reliability(q.type, range, base[0], base[1]);
        best[2] = baseRel;
        // Fit-line centre: the rpm the Setup 8 model says reaches this distance at the table hood.
        ShotSurface.Fit fit = surface.fit(q.type);
        double fitRpm = fit.usable() ? fit.rpmFor(range, base[1]) : Double.NaN;
        double centreRpm = Double.isFinite(fitRpm) && surface.inHull(q.type, range, fitRpm, base[1]) ? fitRpm : base[0];
        for (int i = -2; i <= 2; i++) for (int j = -2; j <= 2; j++) {
            double rpm = centreRpm * (1 + i * c.rpmStepFraction), hood = Math.max(0, Math.min(1, base[1] + j * c.hoodStep));
            p.evaluations++;
            if (!surface.inHull(q.type, range, rpm, hood)) continue;
            double rel = surface.reliability(q.type, range, rpm, hood);
            if (!(rel >= c.minReliability)) continue;
            double bRel = Double.isFinite(best[2]) ? best[2] : -1;
            boolean better = rel > bRel + c.reliabilityTie
                    || Math.abs(rel - bRel) <= c.reliabilityTie && readySec(q, rpm, hood) + 1e-6 < readySec(q, best[0], best[1]);
            if (better) best = new double[]{rpm, hood, rel, 1};
        }
        return best;
    }

    /** Time for the flywheel and hood to reach a setting from where they are (the slower of the two). */
    public double readySec(Request q, double rpm, double hood) {
        double r = Double.isFinite(q.currentRpm) ? Math.abs(rpm - q.currentRpm) / c.rpmSlewPerSec : rpm / c.rpmSlewPerSec;
        double h = Double.isFinite(q.currentHood) ? Math.abs(hood - q.currentHood) * c.hoodFullTravelSec : c.hoodFullTravelSec;
        return Math.max(r, h);
    }

    /** {min, max} measured distance in the table for this ball; null if none. */
    public double[] envelope(BallType type) { return table.rangeEnds(type); }

    private void fallback(Plan p, Request q, double range) {
        double[] base = Double.isFinite(range) ? table.at(q.type, range) : null;
        if (base == null) {
            double r = q.type == BallType.NECTAR ? benchNectarRpm : benchPollenRpm;
            if (r > 0 && Double.isFinite(benchHood)) { base = new double[]{r, benchHood}; p.source = Source.BENCH_FALLBACK; }
        } else p.source = Source.TABLE;
        if (base != null) { p.rpm = base[0] * q.rpmScale; p.hood = base[1]; p.readySec = readySec(q, p.rpm, p.hood); }
        p.effectiveRangeIn = range;
    }

    private static double scale(Request q) { return Double.isFinite(q.tableScale) && q.tableScale > 0 ? q.tableScale : 1; }

    static MovingShot.Config copy(MovingShot.Config m) {
        MovingShot.Config k = new MovingShot.Config();
        k.ballSpeedInPerSec = m.ballSpeedInPerSec; k.releaseDelaySec = m.releaseDelaySec; k.muzzleForwardIn = m.muzzleForwardIn; k.scale = m.scale;
        k.maxValidatedSpeedInPerSec = m.maxValidatedSpeedInPerSec; k.maxValidatedYawDegPerSec = m.maxValidatedYawDegPerSec;
        return k;
    }
}
