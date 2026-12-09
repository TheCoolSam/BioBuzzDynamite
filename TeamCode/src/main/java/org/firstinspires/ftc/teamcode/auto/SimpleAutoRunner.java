package org.firstinspires.ftc.teamcode.auto;

import java.util.List;

/**
 * Runs a {@link SimpleAutoPlan} one loop at a time. Pure logic, no SDK.
 *
 * <p>Each loop the OpMode passes the elapsed time and whether the flywheel is at speed, and gets back
 * what to command. Guarantees:
 * <ul>
 *   <li>Everything is commanded off at {@code totalSec - endReserveSec}.</li>
 *   <li>No new shot sequence starts after {@code noNewShotAfterSec}.</li>
 *   <li>At {@code parkByElapsedSec} the remaining steps are abandoned and the robot goes straight to parking.</li>
 *   <li>A shot never waits forever: spin-up and recovery both time out, and the sequence continues.</li>
 *   <li>Drive power ramps up at {@code slewPerSec} and drops to zero immediately.</li>
 * </ul>
 */
public final class SimpleAutoRunner {
    public static final class Params {
        public double totalSec = 30.0;
        public double endReserveSec = 0.3;
        public double parkByElapsedSec = 25.5;
        public double noNewShotAfterSec = 24.0;
        public double slewPerSec = 3.0;
        public double spinupMaxSec = 4.6;
        /**
         * true = the OpMode's {@code ScoringSequencer} feeds the balls: a SHOOT step only asks for shots
         * ({@link Command#shootRequest}) and counts the releases it reports through {@link #released}. It never feeds
         * by itself, and when the shots do not happen in time they are SKIPPED (never fired when not ready).
         */
        public boolean externalShooter = false;
        public double readyHoldSec = 0.20;
        public double feedPulseSec = 0.35;
        public double minRecoverSec = 0.15;
        public double recoverMaxSec = 1.5;
        public double finalSettleSec = 0.30;
        public double maxDt = 0.25;
    }

    public static final class Command {
        public double x, y, yaw;
        public boolean flywheelOn, feed, intake, done;
        /** External shooter: a SHOOT step wants the sequencer to fire (robot is stopped at the shot spot). */
        public boolean shootRequest;
        public String label = "";
        /** The drive leg being driven right now, else null. */
        public SimpleAutoPlan.Step leg;
        /** What the current step is doing right now. */
        public String status = "";
        /** Most recent notable event (timeouts, skipped steps). Sticks until the next one. */
        public String event = "";
    }

    private enum Phase { SPINUP, FEED, RECOVER, SETTLE }

    private final List<SimpleAutoPlan.Step> steps;
    private final Params p;
    private final int parkIndex;

    private double elapsed;
    private int index;
    private double stepElapsed;
    private boolean stepEntered;
    /** Drive legs end when the commanded power, integrated over time, reaches the leg length (full-power seconds). */
    private double driveProgress;
    private double forwardEquivSec, strafeEquivSec;
    /** Measured position (inches), NaN = not measured: legs are then timed. */
    private double measuredForward = Double.NaN, measuredRight = Double.NaN, legStartForward, legStartRight;

    private Phase phase;
    private double phaseElapsed;
    private double readyFor;
    private int shotsFired;

    private double outX, outY, outYaw;
    private boolean finished;
    private String lastStatus = "";
    private boolean abandoned;

    public SimpleAutoRunner(List<SimpleAutoPlan.Step> steps, Params params) {
        if (steps == null || params == null) throw new IllegalArgumentException("steps and params required");
        if (!(params.totalSec > 0) || !(params.slewPerSec > 0) || !(params.maxDt > 0)
                || Double.isInfinite(params.totalSec) || Double.isInfinite(params.slewPerSec) || Double.isInfinite(params.maxDt)
                || Double.isNaN(params.endReserveSec) || Double.isNaN(params.parkByElapsedSec) || Double.isNaN(params.noNewShotAfterSec)) {
            throw new IllegalArgumentException("totalSec, slewPerSec and maxDt must be positive and finite");
        }
        this.steps = steps;
        this.p = params;
        int park = steps.size();
        for (int i = 0; i < steps.size(); i++) if (steps.get(i).park) { park = i; break; }
        this.parkIndex = park;
        // R12: absolute (accumulated) leg targets from the start: errors of one leg are not carried into the next,
        // and a jump to park drives to the PLANNED park spot from wherever the robot actually is.
        endF = new double[steps.size()]; endR = new double[steps.size()];
        double f = 0, r = 0;
        for (int i = 0; i < steps.size(); i++) {
            SimpleAutoPlan.Step st = steps.get(i);
            if (st.kind == SimpleAutoPlan.Kind.DRIVE && st.inches > 0) { f += st.y * st.inches; r += st.x * st.inches; }
            endF[i] = f; endR[i] = r;
        }
    }

    private final double[] endF, endR;

    /**
     * Planned ABSOLUTE end of the current step from the start, {forward, right} inches (for Pedro: x = forward,
     * y = -right). Includes skipped legs, so after a jump to park it is the planned park spot.
     */
    public double[] plannedEnd() {
        int i = Math.max(0, Math.min(steps.size() - 1, index));
        return steps.isEmpty() ? new double[]{0, 0} : new double[]{endF[i], endR[i]};
    }
    private double originF = Double.NaN, originR = Double.NaN;

    /**
     * Signed distance still to go along the leg's own axis to its ABSOLUTE target (+ = in the leg's direction);
     * NaN without a measured start.
     */
    private double signedRemaining(SimpleAutoPlan.Step s) {
        if (follower || s.inches <= 0 || !Double.isFinite(originF) || !Double.isFinite(measuredForward) || !Double.isFinite(measuredRight)) return Double.NaN;
        if (s.y != 0) return (originF + endF[index] - measuredForward) * Math.signum(s.y);
        return (originR + endR[index] - measuredRight) * Math.signum(s.x);
    }

    public double elapsed() { return elapsed; }
    public int shotsFired() { return shotsFired; }
    public int stepIndex() { return index; }
    public boolean abandoned() { return abandoned; }
    /** The current step is a preload/second SHOOT (robot stopped at the shot spot). */
    public boolean shooting() { return !finished && index < steps.size() && steps.get(index).kind == SimpleAutoPlan.Kind.SHOOT; }
    /** Total full-power-equivalent seconds driven along each axis so far. Used to calibrate speeds. */
    public double forwardEquivalentSeconds() { return forwardEquivSec; }
    public double strafeEquivalentSeconds() { return strafeEquivSec; }

    /** Call before each {@link #update} with odometry, or NaN without: legs then end by distance, not time. */
    public void measured(double forwardIn, double rightIn) {
        measuredForward = forwardIn; measuredRight = rightIn;
        if (Double.isNaN(originF) && Double.isFinite(forwardIn) && Double.isFinite(rightIn) && index == 0 && elapsed <= 0.5) { originF = forwardIn; originR = rightIn; }
    }

    /** A path follower does the driving: call before each {@link #update}; done = it has finished the current leg. */
    public void followed(boolean done) { follower = true; followerDone = done; }

    private boolean follower, followerDone;
    private int releasedThisLoop;
    private boolean shooterFault;

    /** External shooter: call before each {@link #update} with the balls released this loop and whether it faulted. */
    public void released(int balls, boolean fault) { releasedThisLoop = Math.max(0, balls); shooterFault = fault; }

    /**
     * Distance decides when it is measured. If the robot has barely moved by the time the leg should have
     * ended (pod unplugged, or pushing a wall), the timer ends it; it never runs longer than twice the timer.
     */
    private static final double SLOW_IN = 6, MIN_SLOW = 0.35, SETTLE_SEC = 0.3, STOP_EARLY_IN = 0.25;
    private double settle;

    /** Inches left in this leg, NaN when not measured. */
    private double remainingIn(SimpleAutoPlan.Step s) {
        double abs = signedRemaining(s);
        if (Double.isFinite(abs)) return abs;
        if (follower || s.inches <= 0) return Double.NaN;
        double moved = (measuredForward - legStartForward) * s.y + (measuredRight - legStartRight) * s.x;
        return Double.isFinite(moved) ? s.inches - moved : Double.NaN;
    }

    private boolean legDone(SimpleAutoPlan.Step s) {
        if (follower) return followerDone;
        double abs = signedRemaining(s);
        if (Double.isFinite(abs)) {
            double movedHere = Math.abs((measuredForward - legStartForward) * s.y + (measuredRight - legStartRight) * s.x);
            boolean timeUp = driveProgress >= s.seconds;
            // Not moving at all after the leg's time (pod unplugged / stuck): the timer ends it, as before.
            return Math.abs(abs) <= STOP_EARLY_IN || timeUp && (movedHere < 0.25 * s.inches || driveProgress >= 2 * s.seconds);
        }
        double moved = (measuredForward - legStartForward) * s.y + (measuredRight - legStartRight) * s.x;
        boolean timeUp = driveProgress >= s.seconds;
        if (s.inches <= 0 || Double.isNaN(moved) || Double.isInfinite(moved)) return timeUp;
        return moved >= s.inches - STOP_EARLY_IN || timeUp && (moved < 0.25 * s.inches || driveProgress >= 2 * s.seconds);
    }

    /**
     * Wall-clock deadlines (R04/R12): give the real seconds since START before each {@link #update}. Deadlines then
     * use the real time even when a loop stalls; only the drive integration uses the clipped dt.
     */
    public void wallClock(double secondsSinceStart) { wall = secondsSinceStart; }

    private double wall = Double.NaN;

    public Command update(double dt, boolean flywheelAtSpeed) {
        if (!(dt >= 0) || Double.isInfinite(dt)) dt = 0;
        if (dt > p.maxDt) dt = p.maxDt;
        if (Double.isFinite(wall) && wall >= elapsed) {
            double real = wall - elapsed;   // may be longer than the clipped dt after a stall
            elapsed = wall;
            stepElapsed += real;
        } else {
            elapsed += dt;
            stepElapsed += dt;
        }

        Command out = new Command();
        if (finished || elapsed >= p.totalSec - p.endReserveSec) {
            finished = true;
            outX = outY = outYaw = 0;
            out.done = true;
            out.label = "DONE";
            out.status = "finished";
            out.event = lastStatus;
            return out;
        }

        if (!abandoned && elapsed >= p.parkByElapsedSec && index < parkIndex) {
            abandoned = true;
            lastStatus = "RUNNING OUT OF TIME: going to park";
            gotoStep(parkIndex);
        }

        // Skip steps that can no longer run, then enter the current step.
        while (index < steps.size()) {
            SimpleAutoPlan.Step s = steps.get(index);
            if (s.kind == SimpleAutoPlan.Kind.SHOOT && !stepEntered && elapsed >= p.noNewShotAfterSec) {
                lastStatus = "SKIPPED " + s.label + " (too late)";
                gotoStep(index + 1);
                continue;
            }
            if (!stepEntered) enterStep(s);
            break;
        }

        if (index >= steps.size()) {
            finished = true;
            outX = outY = outYaw = 0;
            out.done = true;
            out.label = "DONE";
            out.status = "plan complete";
            out.event = lastStatus;
            return out;
        }

        SimpleAutoPlan.Step s = steps.get(index);
        double tx = 0, ty = 0, tyaw = 0;
        out.label = s.label;
        out.intake = s.intake;

        switch (s.kind) {
            case WAIT:
                if (stepElapsed >= s.seconds) { gotoStep(index + 1); return continueNext(dt, flywheelAtSpeed, out); }
                break;
            case DRIVE: {
                // Stop briefly between legs so the last leg's speed does not carry into this one.
                if (settle > 0 && !follower) {
                    settle -= dt;
                    outX = outY = outYaw = 0;
                    enterStep(s);   // measure this leg from where the robot actually stopped
                    out.flywheelOn = flywheelWanted();
                    out.event = lastStatus;
                    return out;
                }
                // Slow down over the last SLOW_IN inches so the robot stops on the mark instead of sliding past.
                double f = 1;
                double left = remainingIn(s);
                if (Double.isFinite(left)) f = Math.max(MIN_SLOW, Math.min(1, Math.abs(left) / SLOW_IN)) * (left < 0 ? -1 : 1);   // past it: come back
                applySlew(s.x * f, s.y * f, s.yaw * f, dt, out);
                double mag = Math.max(Math.abs(out.x), Math.max(Math.abs(out.y), Math.abs(out.yaw)));
                driveProgress += mag * dt;
                forwardEquivSec += Math.abs(out.y) * dt;
                strafeEquivSec += Math.abs(out.x) * dt;
                // The second clause cannot normally trigger; it stops a drive that somehow never progresses.
                if (legDone(s) || stepElapsed >= 2 * s.seconds + 3.0 / p.slewPerSec + 1.0) {
                    outX = outY = outYaw = 0;
                    settle = SETTLE_SEC;
                    gotoStep(index + 1);
                    return continueNext(dt, flywheelAtSpeed, out);
                }
                out.leg = s;
                out.flywheelOn = flywheelWanted();
                out.event = lastStatus;
                return out;
            }
            case SHOOT:
                if (runShoot(s, dt, flywheelAtSpeed, out)) { gotoStep(index + 1); return continueNext(dt, flywheelAtSpeed, out); }
                break;
            default:
                break;
        }

        applySlew(tx, ty, tyaw, dt, out);
        out.flywheelOn = flywheelWanted();
        out.event = lastStatus;
        return out;
    }

    /** A step ended this loop: run the next one on the same loop so no 20 ms gap is wasted. */
    private Command continueNext(double dt, boolean atSpeed, Command previous) {
        if (index >= steps.size()) {
            finished = true;
            outX = outY = outYaw = 0;
            Command done = new Command();
            done.done = true;
            done.label = "DONE";
            done.status = "plan complete";
            done.event = lastStatus;
            return done;
        }
        return updateNoTime(atSpeed);
    }

    private Command updateNoTime(boolean atSpeed) {
        // Re-enter with zero time so the new step is set up and its first command is produced.
        return update(0, atSpeed);
    }

    private void gotoStep(int next) {
        index = next;
        stepElapsed = 0;
        stepEntered = false;
        followerDone = false;   // that was the previous leg
    }

    private void enterStep(SimpleAutoPlan.Step s) {
        stepEntered = true;
        stepElapsed = 0;
        driveProgress = 0;
        legStartForward = measuredForward;
        legStartRight = measuredRight;
        if (s.kind == SimpleAutoPlan.Kind.SHOOT) {
            phase = Phase.SPINUP;
            phaseElapsed = 0;
            readyFor = 0;
            shotsFired = 0;
        }
    }

    /** @return true when this shoot step is finished. */
    private boolean runShoot(SimpleAutoPlan.Step s, double dt, boolean atSpeed, Command out) {
        phaseElapsed += dt;
        if (p.externalShooter) {
            int got = releasedThisLoop;
            releasedThisLoop = 0;
            shotsFired += got;
            if (shotsFired >= s.shots) {
                out.status = "letting last ball clear";
                if (got > 0) phaseElapsed = 0;
                phase = Phase.SETTLE;
                return phaseElapsed >= p.finalSettleSec;
            }
            if (shooterFault) { lastStatus = "SHOOTER FAULT: remaining shots skipped"; return true; }
            if (got > 0) phaseElapsed = 0;   // each release earns the next ball its own recovery time
            double budget = shotsFired == 0 ? p.spinupMaxSec : p.recoverMaxSec;
            if (phaseElapsed >= budget) {
                lastStatus = (shotsFired == 0 ? "NOT READY IN TIME" : "NEXT BALL NOT READY IN TIME") + ": " + (s.shots - shotsFired) + " shot(s) skipped";
                return true;
            }
            out.shootRequest = true;
            out.status = "shooting " + (shotsFired + 1) + "/" + s.shots + " (waits for every check)";
            return false;
        }
        switch (phase) {
            case SPINUP:
                readyFor = atSpeed ? readyFor + dt : 0;
                if (readyFor >= p.readyHoldSec) {
                    startFeed();
                } else if (phaseElapsed >= p.spinupMaxSec) {
                    lastStatus = "SPIN-UP TIMEOUT: not ready, shot skipped";
                    return true;
                } else {
                    out.status = "spinning up";
                }
                break;
            case FEED:
                out.feed = true;
                out.status = "feeding shot " + (shotsFired + 1) + "/" + s.shots;
                if (phaseElapsed >= p.feedPulseSec) {
                    shotsFired++;
                    phase = shotsFired >= s.shots ? Phase.SETTLE : Phase.RECOVER;
                    phaseElapsed = 0;
                    readyFor = 0;
                    out.feed = false;
                }
                break;
            case RECOVER:
                out.status = "recovering speed";
                if (phaseElapsed >= p.minRecoverSec && atSpeed) {
                    startFeed();
                } else if (phaseElapsed >= p.recoverMaxSec) {
                    lastStatus = "RECOVERY TIMEOUT: not ready, remaining shots skipped";
                    return true;
                }
                break;
            case SETTLE:
                out.status = "letting last ball clear";
                if (phaseElapsed >= p.finalSettleSec) return true;
                break;
            default:
                break;
        }
        return false;
    }

    private void startFeed() {
        phase = Phase.FEED;
        phaseElapsed = 0;
    }

    /** Keep the flywheel on from the start until the last shoot step is done. */
    private boolean flywheelWanted() {
        if (finished) return false;
        for (int i = index; i < steps.size(); i++) {
            if (steps.get(i).kind == SimpleAutoPlan.Kind.SHOOT) return true;
        }
        return false;
    }

    private void applySlew(double tx, double ty, double tyaw, double dt, Command out) {
        outX = slew(outX, tx, dt);
        outY = slew(outY, ty, dt);
        outYaw = slew(outYaw, tyaw, dt);
        out.x = outX;
        out.y = outY;
        out.yaw = outYaw;
    }

    /** Ramp up at slewPerSec; drop to the target at once when it is smaller in magnitude or reverses. */
    private double slew(double current, double target, double dt) {
        if (target == 0) return 0;
        if (current != 0 && Math.signum(current) != Math.signum(target)) current = 0;
        if (Math.abs(target) <= Math.abs(current)) return target;
        double maxStep = p.slewPerSec * dt;
        double delta = target - current;
        return Math.abs(delta) <= maxStep ? target : current + Math.signum(delta) * maxStep;
    }
}
