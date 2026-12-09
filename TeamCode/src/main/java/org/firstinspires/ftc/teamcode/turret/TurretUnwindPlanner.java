package org.firstinspires.ftc.teamcode.turret;

import java.util.Locale;

/**
 * Phase 3 R07: blind-sector planner and predictive unwind for a turret with a bounded travel (e.g. +-120 deg usable).
 *
 * <p>Input is the robot-relative bearing to the HIVE (any representation, e.g. -180..180) and the measured turret angle.
 * Output is a PHYSICAL turret command that always lies inside [minDeg, maxDeg], so the controller (which works in
 * physical, unwrapped degrees) travels between the two sides THROUGH ZERO and never across the rear sector: going from
 * +120 to -110 is a -230 deg move inside the safe interval.
 *
 * <p>Rules:
 * <ul>
 *   <li>Target reachable on the current side: track it (TRACKING / PREDICTIVE_TRACKING / APPROACHING_LIMIT).</li>
 *   <li>Target in the rear sector (unreachable): hold the endpoint on the latched side (LIMIT_HOLD); the bearing is
 *       kept and shooting is blocked. The chassis stays the driver's.</li>
 *   <li>Target reachable only on the OTHER side (a long move through zero): switch sides only when it is inside the
 *       limit by a hysteresis margin for a dwell time (or predicted to be, with enough confidence) - crossing the
 *       numeric +-180 alone never triggers anything.</li>
 *   <li>Predictive: from the measured chassis yaw rate/acceleration over a bounded horizon, start the unwind early
 *       when the target will be reachable on the other side by the time the turret gets there; cancel at once if the
 *       driver reverses.</li>
 *   <li>UNWINDING and REACQUIRING block shots until the turret settles on the target and a fresh vision frame confirms
 *       it.</li>
 * </ul>
 * Pure logic: no hardware. The chassis assist (TurretAimSolver) is separate and still needs the driver's modifier.
 */
public final class TurretUnwindPlanner {
    public enum State { TRACKING, PREDICTIVE_TRACKING, APPROACHING_LIMIT, LIMIT_HOLD, UNWIND_PREPARE, UNWINDING, REACQUIRING, MANUAL, FAULT, IDLE }

    public static final class Config {
        /** Physical command interval (the operational limits), deg. */
        public double minDeg = -120, maxDeg = 120;
        /** APPROACHING_LIMIT inside this margin of a limit, deg. */
        public double approachMarginDeg = 12;
        /** A side switch needs the target this far inside the far limit (hysteresis), deg. */
        public double switchHysteresisDeg = 10;
        /** ...for this long, s (dwell). */
        public double switchDwellSec = 0.20;
        /** Minimum time on one side before another switch (side latch), s. */
        public double sideLatchSec = 0.6;
        /** Prediction horizon cap, s. */
        public double horizonSec = 0.5;
        /** Prediction only with a bearing this certain, deg (1 sigma). */
        public double maxPredictSigmaDeg = 6;
        /** Prediction only with the chassis turning at least this fast, deg/s. */
        public double minPredictYawRate = 40;
        /** Expected unwind speed of the turret, deg/s (from Setup 4b/4c measurement; conservative default). */
        public double unwindDegPerSec = 300;
        /** Settled = within this of the command and slower than settleRate, deg / deg/s. */
        public double settleDeg = 3, settleRateDegPerSec = 40;
        /** Settled this long + a fresh frame before shots are allowed again, s. */
        public double reacquireDwellSec = 0.15;
        /** PREDICTIVE_TRACKING above this |target rate|, deg/s (informational; feedforward is in the controller). */
        public double predictiveRateDegPerSec = 60;
    }

    public static final class Output {
        public State state = State.IDLE;
        /** Physical command, deg, inside [min, max]; NaN = hold where you are. */
        public double commandDeg = Double.NaN;
        /** Target rate to feed forward, deg/s (0 while holding or unwinding). */
        public double feedforwardDegPerSec;
        /** Planner allows a shot (the target still has to be shootable and aimed). */
        public boolean shotAllowed;
        /** +1 = left side, -1 = right side, 0 = none yet. */
        public int side;
        public String why = "";
        /** Continuous (unwrapped) bearing, deg. */
        public double continuousBearingDeg = Double.NaN;
        public boolean nearLimit;
    }

    private final Config c;
    private State state = State.IDLE;
    private double cont = Double.NaN, lastRaw = Double.NaN;
    private int side;
    private double sideSince = Double.NEGATIVE_INFINITY, switchSince = Double.NaN, settledSince = Double.NaN;
    private double lastYawRate = Double.NaN, yawAccel;
    private int predictDir;
    private double unwindGoal = Double.NaN;

    public TurretUnwindPlanner(Config c) {
        if (!(c.minDeg < 0 && c.maxDeg > 0 && c.maxDeg - c.minDeg < 360)) throw new IllegalArgumentException("limits must straddle 0 and be under 360 deg apart");
        this.c = c;
    }

    public Config config() { return c; }

    public State state() { return state; }

    public void reset() { state = State.IDLE; cont = lastRaw = Double.NaN; side = 0; switchSince = settledSince = Double.NaN; unwindGoal = Double.NaN; predictDir = 0; lastYawRate = Double.NaN; }

    /**
     * @param bearingDeg       robot-relative bearing to the target, deg + left, NaN = no target (hold)
     * @param bearingSigmaDeg  its 1-sigma, deg (NaN = unknown: no prediction)
     * @param targetRateDegPerSec how fast the bearing changes (chassis yaw + translation), deg/s
     * @param turretDeg        measured turret angle, deg (NaN = unknown -> FAULT)
     * @param turretRateDegPerSec measured turret rate
     * @param yawRateDegPerSec measured chassis yaw rate, deg/s + left
     * @param visionFresh      a fresh, compensated camera frame confirms the target this loop
     */
    public Output update(double bearingDeg, double bearingSigmaDeg, double targetRateDegPerSec, double turretDeg, double turretRateDegPerSec,
                         double yawRateDegPerSec, boolean visionFresh, boolean manual, boolean fault, double nowSec, double dt) {
        Output o = new Output();
        // Yaw acceleration (smoothed) for the prediction.
        if (Double.isFinite(yawRateDegPerSec) && Double.isFinite(lastYawRate) && dt > 1e-3)
            yawAccel += Math.min(1, dt / 0.1) * ((yawRateDegPerSec - lastYawRate) / dt - yawAccel);
        lastYawRate = Double.isFinite(yawRateDegPerSec) ? yawRateDegPerSec : Double.NaN;

        if (fault || !Double.isFinite(turretDeg)) { state = State.FAULT; o.state = state; o.why = fault ? "turret fault" : "turret angle unknown"; return o; }
        if (manual) { state = State.MANUAL; o.state = state; o.side = side; o.why = "manual"; unwindGoal = Double.NaN; return o; }
        if (side == 0) { side = turretDeg >= 0 ? 1 : -1; sideSince = nowSec; }

        if (!Double.isFinite(bearingDeg)) {
            // No bearing at all: hold where we are (never wander), shots blocked upstream anyway.
            cont = lastRaw = Double.NaN;
            state = State.IDLE; o.state = state; o.side = side; o.why = "no target"; unwindGoal = Double.NaN;
            return o;
        }
        // Continuous bearing (unwrap against the last reading).
        if (!Double.isFinite(cont)) cont = wrap(bearingDeg);
        else cont += wrap(bearingDeg - lastRaw);
        lastRaw = bearingDeg;
        o.continuousBearingDeg = cont;
        double b = wrap(bearingDeg);   // -180..180: the only physical candidate (the interval is < 360 wide around 0)
        boolean reachable = b >= c.minDeg && b <= c.maxDeg;
        int bSide = b >= 0 ? 1 : -1;
        double far = side > 0 ? c.minDeg : c.maxDeg;   // the far limit = the other side's endpoint
        double endpoint = side > 0 ? c.maxDeg : c.minDeg;

        // An unwind in progress: keep going until settled, or cancel if the target swung back.
        if (state == State.UNWINDING || state == State.UNWIND_PREPARE) {
            boolean predictive = state == State.UNWIND_PREPARE;
            if (predictive && predictDir != 0 && Math.signum(yawRateDegPerSec) != predictDir && !(reachable && bSide == side)) {
                // Driver reversed before the target came round: cancel, go back to holding the old side.
                side = -side; sideSince = nowSec; unwindGoal = Double.NaN; predictDir = 0;
                state = State.LIMIT_HOLD;
            } else if (predictive && reachable && bSide == side) {
                state = State.UNWINDING;   // the target arrived: now just a normal unwind toward it
            }
        }

        if (state == State.UNWINDING || state == State.UNWIND_PREPARE) {
            double goal = state == State.UNWINDING && reachable && bSide == side ? b : unwindGoal;
            if (!Double.isFinite(goal)) goal = side > 0 ? Math.min(c.maxDeg - c.switchHysteresisDeg, Math.max(0, b)) : Math.max(c.minDeg + c.switchHysteresisDeg, Math.min(0, b));
            o.commandDeg = clamp(goal);
            if (Math.abs(turretDeg - o.commandDeg) <= c.settleDeg && Math.abs(turretRateDegPerSec) <= c.settleRateDegPerSec && state == State.UNWINDING) {
                state = State.REACQUIRING; settledSince = nowSec;
            }
            o.state = state; o.side = side; o.why = state == State.UNWINDING ? "unwinding through zero" : "early unwind (chassis turning)";
            return o;
        }

        if (reachable && bSide == side || reachable && Math.abs(b - turretDeg) <= c.approachMarginDeg + c.switchHysteresisDeg && b * side > -c.switchHysteresisDeg) {
            // Same side (or near zero): track.
            if (bSide != side && Math.abs(b) > 0) { side = bSide; sideSince = nowSec; }
            o.commandDeg = clamp(b);
            o.feedforwardDegPerSec = targetRateDegPerSec;
            switchSince = Double.NaN;
            if (state == State.REACQUIRING) {
                boolean settled = Math.abs(turretDeg - o.commandDeg) <= c.settleDeg && Math.abs(turretRateDegPerSec) <= c.settleRateDegPerSec;
                if (!settled) settledSince = Double.NaN;
                else if (Double.isNaN(settledSince)) settledSince = nowSec;
                if (settled && visionFresh && nowSec - settledSince >= c.reacquireDwellSec) state = State.TRACKING;
                else { o.state = state; o.side = side; o.why = "reacquiring: confirm target before firing"; return o; }
            }
            boolean nearLimit = b > c.maxDeg - c.approachMarginDeg || b < c.minDeg + c.approachMarginDeg;
            state = nearLimit ? State.APPROACHING_LIMIT : Math.abs(targetRateDegPerSec) > c.predictiveRateDegPerSec ? State.PREDICTIVE_TRACKING : State.TRACKING;
            o.nearLimit = nearLimit;
            o.shotAllowed = true;
            o.state = state; o.side = side;
            return o;
        }

        // Not reachable on our side: hold our endpoint (rear sector) unless a side switch is earned.
        boolean otherSideOk = reachable && bSide != side && Math.abs(b - far) >= c.switchHysteresisDeg;
        if (otherSideOk && nowSec - sideSince >= c.sideLatchSec) {
            if (Double.isNaN(switchSince)) switchSince = nowSec;
            if (nowSec - switchSince >= c.switchDwellSec) { beginUnwind(bSide, b, nowSec); o.commandDeg = clamp(b); o.state = state; o.side = side; o.why = "unwinding through zero"; return o; }
        } else switchSince = Double.NaN;

        // Predictive: the chassis turn will bring the target round to the other side.
        if (!reachable && nowSec - sideSince >= c.sideLatchSec && Double.isFinite(bearingSigmaDeg) && bearingSigmaDeg <= c.maxPredictSigmaDeg
                && Math.abs(yawRateDegPerSec) >= c.minPredictYawRate) {
            double travel = Math.abs(turretDeg - (side > 0 ? c.minDeg + c.switchHysteresisDeg : c.maxDeg - c.switchHysteresisDeg));
            double needT = Math.min(c.horizonSec, travel / Math.max(1, c.unwindDegPerSec));
            // Bearing rate from the chassis: turning left (+) moves the target right (-).
            double rate = Double.isFinite(targetRateDegPerSec) ? targetRateDegPerSec : -yawRateDegPerSec;
            double acc = -yawAccel;
            if (Math.signum(rate + acc * needT) == Math.signum(rate)) {
                double pred = wrap(b + rate * needT + 0.5 * acc * needT * needT);
                int pSide = pred >= 0 ? 1 : -1;
                boolean predReach = pred >= c.minDeg + c.switchHysteresisDeg && pred <= c.maxDeg - c.switchHysteresisDeg;
                if (predReach && pSide != side) {
                    predictDir = (int) Math.signum(yawRateDegPerSec);
                    side = pSide; sideSince = nowSec;
                    unwindGoal = clamp(pred);
                    state = State.UNWIND_PREPARE;
                    o.commandDeg = unwindGoal; o.state = state; o.side = side; o.why = "early unwind (chassis turning)";
                    return o;
                }
            }
        }

        state = State.LIMIT_HOLD;
        o.commandDeg = endpoint;
        o.nearLimit = true;
        o.state = state; o.side = side;
        o.why = String.format(Locale.US, "HIVE at %.0f deg is out of turret reach: turn the robot", b);
        return o;
    }

    private void beginUnwind(int newSide, double b, double now) {
        side = newSide; sideSince = now; switchSince = Double.NaN; unwindGoal = clamp(b); predictDir = 0;
        state = State.UNWINDING;
    }

    private double clamp(double v) { return Math.max(c.minDeg, Math.min(c.maxDeg, v)); }

    static double wrap(double d) { return d - 360 * Math.round(d / 360); }

    public static boolean blocksShot(State s) {
        return s == State.LIMIT_HOLD || s == State.UNWIND_PREPARE || s == State.UNWINDING || s == State.REACQUIRING || s == State.FAULT || s == State.IDLE;
    }
}
