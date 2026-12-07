package org.firstinspires.ftc.teamcode.scoring;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;

import java.util.Locale;

/**
 * THE scoring state machine, shared by BIOBUZZ Match and both autos. Pure logic. It owns the intake, transfer and
 * feeder commands, the flywheel on/off, and which ball the compression and shot are prepared for. Nothing else
 * drives those mechanisms while it runs (eject is an input here, not a separate path).
 *
 * <pre>
 *   IDLE -> LOAD -> STAGE BALL -> IDENTIFY BALL -> PREPARE SHOT -> VERIFY READINESS -> FEED ONE BALL
 *        -> CONFIRM EXIT -> RECOVER RPM -> PREPARE NEXT BALL -> (STAGE BALL | IDLE)            any -> FAULT
 * </pre>
 *
 * <ul>
 *   <li><b>Staging.</b> With the DC feeder installed, the transfer brings a ball to the stage sensor and stops; the
 *       feeder holds it AWAY from the flywheel and is the only thing that releases it. Without the feeder (today's
 *       robot) the transfer does both jobs, and on spin-up it backs off briefly so a preload touching the wheel is
 *       pulled clear. A ball at the colour sensor is "staged", not "ready": readiness is decided here.</li>
 *   <li><b>Identity is latched.</b> The ball type is read from several sensor readings in IDENTIFY and then frozen
 *       until the shot is confirmed. The colour sensor cannot change compression, hood, rpm or type mid-shot.
 *       {@link Output#freezeShotSettings} tells the caller to hold hood and rpm too.</li>
 *   <li><b>Interlocks (automatic shot).</b> Staged + identified ball, flywheel within tolerance and stable for the
 *       settle time, compression CALIBRATED and ready, hood ready, aim OK (valid target, right alliance, known HIVE
 *       orientation, aim error in tolerance, turret feedback valid when aiming needs it), no jam, no e-stop. Rechecked
 *       every loop until the feeder starts; once the ball is going in, settings stay frozen.</li>
 *   <li><b>Manual shot</b> (deliberate fallback for bad vision): skips only the aim/target interlock and the
 *       compression ESTIMATE when compression is uncalibrated (its servo is then not driven at all). It still needs a
 *       ball, a stable flywheel, no jam and no e-stop, and the status always says MANUAL.</li>
 *   <li><b>Shot evidence.</b> A release needs the ball to leave the stage sensor (if fitted) and/or an rpm dip that is
 *       NOT explained by a setpoint change, a battery sag, or a frozen encoder. A dip is evidence of a release, never
 *       proof of a score. A dip BEFORE feeding means a ball is touching the wheel: reported, transfer backed off.</li>
 *   <li>Every wait has a timeout. Nothing feeds or reverses forever. FAULT stops ball movement until the shoot
 *       buttons are released.</li>
 * </ul>
 */
public final class ScoringSequencer {
    public enum State { IDLE, LOAD, STAGE_BALL, IDENTIFY_BALL, PREPARE_SHOT, VERIFY_READINESS, FEED_ONE_BALL, CONFIRM_EXIT, RECOVER_RPM, PREPARE_NEXT_BALL, FAULT }

    public static final class Config {
        public double rpmTolerance = 0.04, rpmSettleSec = 0.15, spinupTimeoutSec = 5.0;
        public double stageSettleSec = 0.08, identifyTimeoutSec = 0.5;
        public int identifyReadings = 3;
        public double feedTimeoutSec = 1.0, confirmWindowSec = 0.35, recoverTimeoutSec = 2.5, prepareNextTimeoutSec = 1.5;
        public double shotDropFraction = 0.05, setpointChangeFraction = 0.02, batterySagVolts = 1.0;
        /** Legacy (no feeder): back the transfer off this long when the flywheel starts with a ball possibly staged. */
        public double legacyBackoffSec = 0.15;
        /** Feeder reverse at this power while holding a staged ball (0 = just stop; BRAKE holds it). */
        public double feederHoldPower = 0.0;
        /** Encoder reading identical for this many loops while commanded at speed = encoder fault. */
        public int frozenEncoderLoops = 25;
    }

    public static final class Input {
        public double nowSec;
        /** Flywheel wanted (driver toggle, auto, or a ball staged with auto-spin on). */
        public boolean flywheelEnabled;
        /** Hold to shoot automatically (fires each ball when every interlock passes). */
        public boolean autoShoot;
        /** Deliberate manual shot (fallback). */
        public boolean manualShoot;
        public boolean collect, eject;
        public double rpm = Double.NaN, targetRpm, batteryVolts = Double.NaN;
        /** Stage sensor fitted and taught; a ball is at it; its type reading (null = unknown). */
        public boolean stageSensor, ballAtStage;
        public BallType sensedType;
        /** The ball type to use when there is no sensor (driver's selection). */
        public BallType fallbackType = BallType.POLLEN;
        public boolean compCalibrated, compReady, hoodReady = true;
        /** Targeting + turret say the aim is good right now; aimWhy says why not. */
        public boolean aimOk;
        public String aimWhy = "";
        public boolean feederFitted;
        public boolean jamFault, estop;
    }

    public static final class Output {
        public State state;
        public double intake, transfer, feeder;
        public boolean flywheelOn;
        /** The ball the shot is prepared for (latched while shooting). */
        public BallType ball;
        /** Compression: true = pollen SHOOT (squeezed) setting, false = LOAD (open / nectar). */
        public boolean compressionShoot;
        /** Hold hood and rpm exactly as they are (a ball is going in). */
        public boolean freezeShotSettings;
        public boolean shotReleased;
        public String releaseEvidence = "";
        public boolean manual;
        public String status = "", waitingFor = "";
        public boolean ready;
    }

    private final Config c;
    private State state = State.IDLE;
    private double enteredAt, inTolSince = Double.NaN, backoffUntil = Double.NEGATIVE_INFINITY;
    private BallType latched, voteType;
    private int votes, shots, frozenCount;
    private double lastRpm = Double.NaN, feedRpm, feedTarget, feedBattery, minRpm, lastTarget = Double.NaN;
    private boolean sensorCleared, dipSeen, manualShot, wasEnabled;
    private String fault = "", lastEvidence = "", warning = "";

    public ScoringSequencer(Config c) { this.c = c; }

    public State state() { return state; }

    public int shotsReleased() { return shots; }

    public BallType latchedBall() { return latched; }

    public String warning() { return warning; }

    public Output update(Input in) {
        Output o = new Output();
        double now = in.nowSec;
        boolean shootReq = in.autoShoot || in.manualShoot;
        // Flywheel speed tracking (shared by every state).
        boolean rpmOk = Double.isFinite(in.rpm) && in.targetRpm > 0;
        frozenCount = rpmOk && in.rpm == lastRpm && in.rpm != 0 ? frozenCount + 1 : 0;
        lastRpm = in.rpm;
        boolean encoderFrozen = frozenCount >= c.frozenEncoderLoops;
        boolean inTol = rpmOk && !encoderFrozen && Math.abs(Math.abs(in.rpm) - in.targetRpm) <= c.rpmTolerance * in.targetRpm;
        if (inTol) { if (Double.isNaN(inTolSince)) inTolSince = now; } else inTolSince = Double.NaN;
        boolean stable = inTol && now - inTolSince >= c.rpmSettleSec;
        boolean setpointMoved = Double.isFinite(lastTarget) && Math.abs(in.targetRpm - lastTarget) > c.setpointChangeFraction * Math.max(1, lastTarget);
        lastTarget = in.targetRpm;

        // Legacy back-off when the wheel starts with a ball possibly against it.
        if (in.flywheelEnabled && !wasEnabled && !in.feederFitted && (in.ballAtStage || !in.stageSensor)) backoffUntil = now + c.legacyBackoffSec;
        wasEnabled = in.flywheelEnabled;

        if (in.estop) { go(State.FAULT, now); fault = "EMERGENCY STOP"; }
        if (in.jamFault && state != State.FAULT) { go(State.FAULT, now); fault = "jam: " + "see transfer/feeder"; }

        boolean ballStaged = in.stageSensor ? in.ballAtStage : shootReq;   // no sensor: assume a ball when asked to shoot
        switch (state) {
            case IDLE:
                latched = null;
                if (in.stageSensor && in.ballAtStage) go(State.STAGE_BALL, now);
                else if (in.collect) go(State.LOAD, now);
                else if (!in.stageSensor && shootReq) go(State.IDENTIFY_BALL, now);
                break;
            case LOAD:
                if (in.stageSensor && in.ballAtStage) go(State.STAGE_BALL, now);
                else if (!in.collect && !(shootReq && !in.stageSensor)) go(State.IDLE, now);
                else if (!in.stageSensor && shootReq) go(State.IDENTIFY_BALL, now);
                break;
            case STAGE_BALL:
                if (in.stageSensor && !in.ballAtStage) { go(in.collect ? State.LOAD : State.IDLE, now); break; }
                if (now - enteredAt >= c.stageSettleSec) go(State.IDENTIFY_BALL, now);
                break;
            case IDENTIFY_BALL:
                if (!in.stageSensor) { latched = in.fallbackType; go(State.PREPARE_SHOT, now); break; }
                if (!in.ballAtStage) { go(State.IDLE, now); break; }
                if (in.sensedType != null) {
                    votes = in.sensedType == voteType ? votes + 1 : 1;
                    voteType = in.sensedType;
                }
                if (votes >= c.identifyReadings) { latched = voteType; go(State.PREPARE_SHOT, now); }
                else if (now - enteredAt > c.identifyTimeoutSec) { latched = in.fallbackType; warning = "ball colour unclear: using " + in.fallbackType; go(State.PREPARE_SHOT, now); }
                break;
            case PREPARE_SHOT:
                if (in.stageSensor && !in.ballAtStage) { go(State.IDLE, now); break; }
                if (shootReq) go(State.VERIFY_READINESS, now);
                break;
            case VERIFY_READINESS: {
                if (!shootReq) { go(State.PREPARE_SHOT, now); break; }
                if (in.stageSensor && !in.ballAtStage) { go(State.IDLE, now); break; }
                String why = blockers(in, stable, encoderFrozen, ballStaged);
                o.waitingFor = why;
                if (why.isEmpty()) {
                    manualShot = !in.autoShoot && in.manualShoot;
                    feedRpm = Math.abs(in.rpm); feedTarget = in.targetRpm; feedBattery = in.batteryVolts; minRpm = feedRpm;
                    sensorCleared = !in.stageSensor; dipSeen = false;
                    go(State.FEED_ONE_BALL, now);
                } else if (in.flywheelEnabled && !rpmOk && now - enteredAt > c.spinupTimeoutSec) fail("flywheel has no speed reading", now);
                else if (in.flywheelEnabled && rpmOk && !inTol && now - enteredAt > c.spinupTimeoutSec) fail("flywheel never reached " + Math.round(in.targetRpm) + " rpm", now);
                break;
            }
            case FEED_ONE_BALL:
            case CONFIRM_EXIT: {
                if (rpmOk) minRpm = Math.min(minRpm, Math.abs(in.rpm));
                if (in.stageSensor && !in.ballAtStage) sensorCleared = true;
                String dip = classifyDip(in, setpointMoved, encoderFrozen);
                if (dip.equals("release")) dipSeen = true;
                if (state == State.FEED_ONE_BALL) {
                    if (sensorCleared || dipSeen) go(State.CONFIRM_EXIT, now);
                    else if (now - enteredAt > c.feedTimeoutSec) fail("fed " + c.feedTimeoutSec + " s, ball did not leave: stuck before the wheel?", now);
                } else if (dipSeen || now - enteredAt > c.confirmWindowSec) {
                    shots++;
                    o.shotReleased = true;
                    lastEvidence = (sensorCleared && in.stageSensor ? "ball left sensor" : "") + (dipSeen ? (in.stageSensor ? " + " : "") + String.format(Locale.US, "rpm dip %.0f%%", 100 * (feedRpm - minRpm) / Math.max(1, feedRpm))
                            : " (no rpm dip: " + dip + ")");
                    o.releaseEvidence = lastEvidence;
                    go(State.RECOVER_RPM, now);
                }
                break;
            }
            case RECOVER_RPM:
                if (stable) go(State.PREPARE_NEXT_BALL, now);
                else if (now - enteredAt > c.recoverTimeoutSec) fail("flywheel did not recover after the shot", now);
                break;
            case PREPARE_NEXT_BALL:
                latched = null;
                votes = 0;
                if (in.stageSensor && in.ballAtStage && now - enteredAt > c.stageSettleSec) go(State.STAGE_BALL, now);
                else if (!in.stageSensor) go(shootReq ? State.IDENTIFY_BALL : State.IDLE, now);
                else if (!shootReq && !in.collect) go(State.IDLE, now);
                else if (now - enteredAt > c.prepareNextTimeoutSec) go(in.collect ? State.LOAD : State.IDLE, now);
                break;
            case FAULT:
                if (!in.estop && !in.jamFault && !shootReq) { fault = ""; go(State.IDLE, now); }
                break;
            default: break;
        }

        // Unexpected contact: rpm falls while NOT feeding and the setpoint did not move.
        warning = "";
        if (stableBefore && rpmOk && !setpointMoved && (state == State.PREPARE_SHOT || state == State.VERIFY_READINESS)
                && Math.abs(in.rpm) < in.targetRpm * (1 - c.shotDropFraction)) {
            warning = "rpm dropped without feeding: ball touching the wheel?";
            if (!in.feederFitted) backoffUntil = now + c.legacyBackoffSec;
        }
        stableBefore = stable;

        // ---------------------------------------------------------------- outputs
        o.state = state;
        o.manual = manualShot && (state == State.FEED_ONE_BALL || state == State.CONFIRM_EXIT);
        o.ball = latched != null ? latched : in.stageSensor && in.sensedType != null ? in.sensedType : in.fallbackType;
        boolean shooting = state == State.FEED_ONE_BALL || state == State.CONFIRM_EXIT;
        o.freezeShotSettings = shooting || state == State.VERIFY_READINESS && o.waitingFor.isEmpty();
        // Pollen: open (LOAD) while it travels and after a shot; squeezed once staged + identified.
        boolean holdingPollen = latched == BallType.POLLEN && (state == State.PREPARE_SHOT || state == State.VERIFY_READINESS || shooting || state == State.RECOVER_RPM);
        o.compressionShoot = holdingPollen;
        o.flywheelOn = state != State.FAULT || !fault.equals("EMERGENCY STOP") ? in.flywheelEnabled || shootReq : false;
        if (in.estop) o.flywheelOn = false;

        double intake = 0, transfer = 0, feeder = 0;
        boolean staged = in.stageSensor && in.ballAtStage;
        if (in.eject && !in.estop) { intake = -1; transfer = -1; feeder = in.feederFitted ? -1 : 0; }
        else if (state == State.FAULT) { intake = in.collect && !in.jamFault && !in.estop ? 1 : 0; }
        else {
            if (in.collect) intake = 1;
            if (in.feederFitted) {
                // Transfer brings balls up to the stage and stops; the feeder alone releases.
                if ((in.collect || state == State.PREPARE_NEXT_BALL || state == State.LOAD) && !staged) transfer = 1;
                feeder = shooting ? 1 : (staged ? -c.feederHoldPower : 0);
            } else {
                // Legacy: the transfer is the feeder. It lifts until the sensor sees a ball, then waits for the shot.
                if (shooting) transfer = 1;
                else if ((in.collect || state == State.PREPARE_NEXT_BALL) && !staged && !(!in.stageSensor && in.flywheelEnabled)) transfer = 1;
                if (shooting) intake = Math.max(intake, 1);
            }
        }
        if (now < backoffUntil && !shooting && !in.eject) { transfer = -1; if (!in.feederFitted) intake = 0; }
        o.intake = intake; o.transfer = transfer; o.feeder = feeder;
        o.ready = state == State.VERIFY_READINESS && o.waitingFor.isEmpty() || state == State.PREPARE_SHOT && blockers(in, stable, encoderFrozen, ballStaged || latched != null).isEmpty();
        o.status = describe(in, o);
        return o;
    }

    private boolean stableBefore;

    private String blockers(Input in, boolean stable, boolean encoderFrozen, boolean ballStaged) {
        if (in.estop) return "e-stop";
        if (in.jamFault) return "jam";
        if (!ballStaged) return "no ball staged";
        if (latched == null) return "ball not identified";
        if (!in.flywheelEnabled && !(in.autoShoot || in.manualShoot)) return "flywheel off";
        if (encoderFrozen) return "flywheel encoder frozen";
        if (!stable) return "flywheel not at speed";
        boolean manual = !in.autoShoot && in.manualShoot;
        if (in.compCalibrated && !in.compReady) return "compression moving";
        if (!in.compCalibrated && !manual) return "compression not calibrated (manual shot only)";
        if (!in.hoodReady) return "hood moving";
        if (!manual && !in.aimOk) return in.aimWhy == null || in.aimWhy.isEmpty() ? "aim not ready" : in.aimWhy;
        return "";
    }

    /** Why the rpm fell, if it did: "release", or the other explanation. */
    private String classifyDip(Input in, boolean setpointMoved, boolean encoderFrozen) {
        if (encoderFrozen || !Double.isFinite(in.rpm)) return "encoder fault";
        double drop = (feedRpm - minRpm) / Math.max(1, feedRpm);
        if (drop < c.shotDropFraction) return "no dip";
        if (Math.abs(in.targetRpm - feedTarget) > c.setpointChangeFraction * Math.max(1, feedTarget) || setpointMoved) return "setpoint changed";
        if (Double.isFinite(feedBattery) && Double.isFinite(in.batteryVolts) && feedBattery - in.batteryVolts > c.batterySagVolts) return "battery sag";
        return "release";
    }

    private void fail(String why, double now) { fault = why; go(State.FAULT, now); }

    private void go(State s, double now) {
        if (s == state) return;
        state = s;
        enteredAt = now;
        if (s != State.IDENTIFY_BALL) { votes = 0; voteType = null; }
    }

    private String describe(Input in, Output o) {
        String s = state + (o.ball != null ? " " + o.ball : "");
        if (state == State.FAULT) return s + " (" + fault + "): let go of shoot to reset";
        if (o.manual) s += " MANUAL";
        if (!o.waitingFor.isEmpty()) s += " | waiting: " + o.waitingFor;
        if (!in.feederFitted) s += " | NO FEEDER: transfer feeds";
        if (!warning.isEmpty()) s += " | " + warning;
        return s + String.format(Locale.US, " | released %d%s", shots, lastEvidence.isEmpty() ? "" : " (last: " + lastEvidence + ")");
    }
}
