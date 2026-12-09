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
 *   <li><b>Ball path architecture is explicit</b> ({@link Architecture}): INTEGRATED_TRANSFER (the transfer stages
 *       AND releases) or DEDICATED_FEEDER (the transfer stages, the DC feeder alone releases). A configured feeder
 *       that is missing is a BALL PATH fault, never a silent switch to the other architecture.</li>
 *   <li><b>Possession needs evidence.</b> A shoot request is not a ball. Evidence = the stage sensor sees one, or a
 *       KNOWN count (auto preload, driver reconciliation). Without evidence automatic shots are blocked; a deliberate
 *       manual shot may still be fired (the operator asserts the ball), labelled MANUAL.</li>
 *   <li><b>Identity is latched.</b> The type is read from several readings and frozen until the shot is over. An
 *       unclear colour is NEVER silently treated as pollen for an automatic shot: it stays unknown unless the type was
 *       EXPLICITLY chosen (driver selection / auto preload setting).</li>
 *   <li><b>Interlocks (automatic shot).</b> Ball path OK, possession, identified ball, flywheel stable, compression
 *       CALIBRATED + ready + set for THIS ball, hood CALIBRATED + ready, aim OK, no jam, no e-stop, not cancelled.
 *       Rechecked every loop until the ball is committed; then settings stay frozen.</li>
 *   <li><b>Release evidence</b> is graded ({@link Evidence}): feed commanded &lt; stage cleared / rpm dip &lt; release
 *       probable (both) &lt; exit confirmed (exit sensor). A timeout alone is not a release and is not counted; an rpm
 *       dip explained by a setpoint change, battery sag, wheel stall or encoder fault is not a release; a release is
 *       never a score.</li>
 *   <li><b>One ball at a time.</b> During a feed the transfer does not push the next ball (dedicated feeder), and the
 *       release mechanism stops {@link Config#feedAfterClearSec} after the stage clears.</li>
 *   <li><b>Burst cadence (Worlds W04, OFF by default)</b>: with {@link Config#burstRpmTolerance} set, the NEXT ball of
 *       the SAME type within {@link Config#burstWindowSec} of a release may feed once the wheel is back within that
 *       wider band, with no settle wait. Still one ball per feed, and every other interlock (possession, identity,
 *       compression set for this ball, hood, aim, jam, e-stop) is checked as always. Manual shots never burst.</li>
 *   <li><b>E-stop overrides everything</b> (feed, back-off, eject, jam recovery). Cancel stops NEW feeds until shoot is
 *       released. Every wait has a timeout. FAULT stops ball movement until the shoot buttons are released.</li>
 * </ul>
 */
public final class ScoringSequencer {
    public enum State { IDLE, LOAD, STAGE_BALL, IDENTIFY_BALL, PREPARE_SHOT, VERIFY_READINESS, FEED_ONE_BALL, CONFIRM_EXIT, RECOVER_RPM, PREPARE_NEXT_BALL, FAULT }

    public enum Architecture { INTEGRATED_TRANSFER, DEDICATED_FEEDER }

    /** How much we know about the last release, weakest first. */
    public enum Evidence { NONE, FEED_COMMANDED, STAGE_CLEARED, RPM_DIP, RELEASE_PROBABLE, EXIT_CONFIRMED }

    /** The ball path as the driver/log sees it (R03 state model). */
    public enum BallState { EMPTY, COLLECTING, IN_TRANSIT, STAGED, IDENTIFIED, PREPARED, READY, COMMITTED, RELEASED_PROBABLE, EXIT_CONFIRMED, UNKNOWN, JAM, FAULT }

    public static final class Config {
        public double rpmTolerance = 0.04, rpmSettleSec = 0.15, spinupTimeoutSec = 5.0;
        public double stageSettleSec = 0.08, identifyTimeoutSec = 0.5;
        public int identifyReadings = 3;
        public double feedTimeoutSec = 1.0, confirmWindowSec = 0.35, recoverTimeoutSec = 2.5, prepareNextTimeoutSec = 1.5;
        public double shotDropFraction = 0.05, setpointChangeFraction = 0.02, batterySagVolts = 1.0;
        /** A dip deeper than this that does not recover is a wheel stall/jam, not a release. */
        public double stallDropFraction = 0.5;
        /** Keep the release mechanism running this long after the stage clears (Setup 7 measures it), then stop. */
        public double feedAfterClearSec = 0.12;
        /** Integrated transfer: back the transfer off this long when the flywheel starts with a ball possibly staged. */
        public double legacyBackoffSec = 0.15;
        /** Feeder reverse at this power while holding a staged ball (0 = just stop; BRAKE holds it). */
        public double feederHoldPower = 0.0;
        /** Speed reading identical for this long while NOT at the setpoint = encoder fault (steady at speed is fine). */
        public double frozenEncoderSec = 0.6;
        /** Legacy loop-count setting, kept for old callers; converted at 50 Hz if frozenEncoderSec is NaN. */
        public int frozenEncoderLoops = 25;
        /**
         * Burst cadence (W04): rpm band (fraction of the target) for the next same-type ball right after a release.
         * NaN = OFF (default): every ball waits for {@link #rpmTolerance} plus {@link #rpmSettleSec}. Only turn it on
         * after Setup 8 trials show that shots at the lower speed still go in.
         */
        public double burstRpmTolerance = Double.NaN;
        /** A burst only continues this long after the previous release. */
        public double burstWindowSec = 1.0;
    }

    public static final class Input {
        public double nowSec;
        /** Flywheel wanted (driver toggle, auto, or a ball staged with auto-spin on). */
        public boolean flywheelEnabled;
        /** Hold to shoot automatically (fires each ball when every interlock passes). */
        public boolean autoShoot;
        /** Deliberate manual shot (fallback). */
        public boolean manualShoot;
        /** Cancel: no new feed until both shoot buttons are released. */
        public boolean cancel;
        public boolean collect, eject;
        public double rpm = Double.NaN, targetRpm, batteryVolts = Double.NaN;
        /** Flywheel readiness judged outside (open-loop power mode, where there is no rpm target). NaN rpm then OK. */
        public Boolean externalSpeedReady;
        /** Stage sensor fitted and taught; a ball is at it; its type reading (null = unknown). */
        public boolean stageSensor, ballAtStage;
        public BallType sensedType;
        /** Optional exit sensor after the release point (none on Ragnar today). */
        public boolean exitSensor, ballAtExit;
        /** The ball type to use when the sensor cannot tell (driver's selection / auto preload setting). */
        public BallType fallbackType = BallType.POLLEN;
        /** The fallback type was CHOSEN by a person (not just a default). Needed for automatic shots on it. */
        public boolean fallbackExplicit;
        /** Balls known to be held (auto preload count, driver reconciliation); -1 = unknown. */
        public int knownBalls = -1;
        public boolean compCalibrated, compReady, hoodReady = true;
        /** The ball the compression is currently set for (null = not driven / unknown). */
        public BallType compSetFor;
        /** Hood servo present and its positions calibrated (Setup 5). Automatic shots need it. */
        public boolean hoodCalibrated = true;
        /** Targeting + turret say the aim is good right now; aimWhy says why not. */
        public boolean aimOk;
        public String aimWhy = "";
        /** Architecture: null = legacy callers (derived from feederFitted). */
        public Architecture architecture;
        /** The feeder motor is mapped (only meaningful for DEDICATED_FEEDER). */
        public boolean feederPresent;
        /** Legacy: true = DEDICATED_FEEDER with the feeder present. */
        public boolean feederFitted;
        public boolean jamFault, estop;
    }

    public static final class Output {
        public State state;
        public BallState ballState = BallState.EMPTY;
        public double intake, transfer, feeder;
        public boolean flywheelOn;
        /** The ball the shot is prepared for (latched while shooting); null = unknown. */
        public BallType ball;
        /** Compression: true = pollen SHOOT (squeezed) setting, false = LOAD (open / nectar). */
        public boolean compressionShoot;
        /** Hold hood and rpm exactly as they are (a ball is going in). */
        public boolean freezeShotSettings;
        /** A release with evidence (stage cleared, rpm dip, or exit). Counted. Never a score. */
        public boolean shotReleased;
        /** A feed ended WITHOUT any release evidence (timeout). Not counted as a release. */
        public boolean feedNoEvidence;
        public Evidence evidence = Evidence.NONE;
        public String releaseEvidence = "";
        public boolean manual;
        public String status = "", waitingFor = "";
        public boolean ready;
        /** The ball path itself cannot work (configured feeder missing): feeding is blocked. */
        public boolean ballPathFault;
    }

    private final Config c;
    private State state = State.IDLE;
    private double enteredAt, inTolSince = Double.NaN, backoffUntil = Double.NEGATIVE_INFINITY, rpmSameSince = Double.NaN, clearedAt = Double.NaN;
    private BallType latched, voteType;
    private boolean latchedExplicit;
    private int votes, shots, unconfirmed;
    private double lastRpm = Double.NaN, feedRpm, feedTarget, feedBattery, minRpm, lastTarget = Double.NaN;
    private boolean sensorCleared, dipSeen, exitSeen, manualShot, wasEnabled, cancelled, stableBefore;
    private String fault = "", lastEvidence = "", warning = "";
    private Evidence lastEvidenceLevel = Evidence.NONE;
    private double lastReleaseAt = Double.NEGATIVE_INFINITY;
    private BallType lastReleaseType;
    private boolean bursting;

    public ScoringSequencer(Config c) { this.c = c; }

    public State state() { return state; }

    /** Releases WITH evidence. */
    public int shotsReleased() { return shots; }

    /** Feeds that ended without any release evidence. */
    public int unconfirmedFeeds() { return unconfirmed; }

    public BallType latchedBall() { return latched; }

    public String warning() { return warning; }

    public String fault() { return fault; }

    public Output update(Input in) {
        Output o = new Output();
        double now = in.nowSec;
        boolean shootReq = in.autoShoot || in.manualShoot;
        if (in.cancel && shootReq) cancelled = true;
        if (!shootReq) cancelled = false;
        Architecture arch = in.architecture != null ? in.architecture : in.feederFitted ? Architecture.DEDICATED_FEEDER : Architecture.INTEGRATED_TRANSFER;
        boolean feederPresent = in.architecture != null ? in.feederPresent : in.feederFitted;
        boolean dedicated = arch == Architecture.DEDICATED_FEEDER;
        o.ballPathFault = dedicated && !feederPresent;

        // Flywheel speed tracking (shared by every state).
        boolean extSpeed = in.externalSpeedReady != null;
        boolean rpmOk = extSpeed || Double.isFinite(in.rpm) && in.targetRpm > 0;
        boolean inTolRaw = extSpeed ? in.externalSpeedReady : rpmOk && Math.abs(Math.abs(in.rpm) - in.targetRpm) <= c.rpmTolerance * in.targetRpm;
        // Frozen encoder: time- and setpoint-aware. A steady, quantized reading AT the setpoint is normal.
        double frozenSec = Double.isFinite(c.frozenEncoderSec) ? c.frozenEncoderSec : c.frozenEncoderLoops * 0.02;
        if (!extSpeed && rpmOk && in.rpm == lastRpm && in.rpm != 0 && !inTolRaw && in.flywheelEnabled) { if (Double.isNaN(rpmSameSince)) rpmSameSince = now; }
        else rpmSameSince = Double.NaN;
        boolean encoderFrozen = Double.isFinite(rpmSameSince) && now - rpmSameSince >= frozenSec;
        lastRpm = in.rpm;
        boolean inTol = inTolRaw && !encoderFrozen;
        if (inTol) { if (Double.isNaN(inTolSince)) inTolSince = now; } else inTolSince = Double.NaN;
        boolean stable = inTol && now - inTolSince >= (extSpeed ? 0 : c.rpmSettleSec);
        // W04 burst: same-type follow-up ball, shortly after a release, automatic shot, closed-loop speed only.
        boolean burstBand = !extSpeed && rpmOk && !encoderFrozen && Double.isFinite(c.burstRpmTolerance) && c.burstRpmTolerance > c.rpmTolerance
                && Math.abs(Math.abs(in.rpm) - in.targetRpm) <= Math.min(0.2, c.burstRpmTolerance) * in.targetRpm;
        boolean burstWindow = Double.isFinite(c.burstRpmTolerance) && in.autoShoot && now - lastReleaseAt <= c.burstWindowSec;
        boolean setpointMoved = Double.isFinite(lastTarget) && Math.abs(in.targetRpm - lastTarget) > c.setpointChangeFraction * Math.max(1, lastTarget);
        lastTarget = in.targetRpm;

        // Integrated transfer: back off when the wheel starts with a ball possibly against it.
        if (in.flywheelEnabled && !wasEnabled && !dedicated && (in.ballAtStage || !in.stageSensor)) backoffUntil = now + c.legacyBackoffSec;
        wasEnabled = in.flywheelEnabled;

        if (in.estop) { go(State.FAULT, now); fault = "EMERGENCY STOP"; }
        if (in.jamFault && state != State.FAULT) { go(State.FAULT, now); fault = "jam: see transfer/feeder"; }

        boolean possession = in.stageSensor ? in.ballAtStage : in.knownBalls > 0;
        boolean manualReq = in.manualShoot && !in.autoShoot;
        boolean ballStaged = possession || manualReq && !in.stageSensor;   // manual: the operator asserts the ball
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
                if (!in.stageSensor) { latch(in.fallbackType, in.fallbackExplicit); go(State.PREPARE_SHOT, now); break; }
                if (!in.ballAtStage) { go(State.IDLE, now); break; }
                if (in.sensedType != null) {
                    votes = in.sensedType == voteType ? votes + 1 : 1;
                    voteType = in.sensedType;
                }
                if (votes >= c.identifyReadings) { latch(voteType, true); go(State.PREPARE_SHOT, now); }
                else if (now - enteredAt > c.identifyTimeoutSec) {
                    // Unclear colour: the type is only what a PERSON chose, else unknown (blocks automatic shots).
                    latch(in.fallbackExplicit ? in.fallbackType : null, in.fallbackExplicit);
                    warning = in.fallbackExplicit ? "ball colour unclear: using the chosen " + in.fallbackType : "ball colour unclear: type UNKNOWN";
                    go(State.PREPARE_SHOT, now);
                }
                break;
            case PREPARE_SHOT:
                if (in.stageSensor && !in.ballAtStage) { go(State.IDLE, now); break; }
                if (!in.stageSensor && !shootReq && in.knownBalls == 0) { go(State.IDLE, now); break; }
                if (shootReq) go(State.VERIFY_READINESS, now);
                break;
            case VERIFY_READINESS: {
                if (!shootReq) { go(State.PREPARE_SHOT, now); break; }
                if (in.stageSensor && !in.ballAtStage) { go(State.IDLE, now); break; }
                boolean burstOk = burstWindow && burstBand && latched != null && latched == lastReleaseType;
                String why = blockers(in, stable || burstOk, encoderFrozen, ballStaged, o.ballPathFault);
                o.waitingFor = why;
                if (why.isEmpty()) {
                    manualShot = manualReq;
                    feedRpm = Double.isFinite(in.rpm) ? Math.abs(in.rpm) : Double.NaN; feedTarget = in.targetRpm; feedBattery = in.batteryVolts; minRpm = feedRpm;
                    sensorCleared = false; dipSeen = false; exitSeen = false; clearedAt = Double.NaN;
                    bursting = burstOk && !stable;
                    go(State.FEED_ONE_BALL, now);
                } else if (in.flywheelEnabled && !rpmOk && now - enteredAt > c.spinupTimeoutSec) fail("flywheel has no speed reading", now);
                else if (in.flywheelEnabled && rpmOk && !inTol && now - enteredAt > c.spinupTimeoutSec)
                    fail(encoderFrozen ? "flywheel encoder frozen" : "flywheel never reached " + Math.round(in.targetRpm) + " rpm", now);
                break;
            }
            case FEED_ONE_BALL:
            case CONFIRM_EXIT: {
                if (Double.isFinite(in.rpm)) minRpm = Double.isFinite(minRpm) ? Math.min(minRpm, Math.abs(in.rpm)) : Math.abs(in.rpm);
                if (in.stageSensor && !in.ballAtStage && !sensorCleared) { sensorCleared = true; clearedAt = now; }
                if (in.exitSensor && in.ballAtExit) exitSeen = true;
                String dip = classifyDip(in, setpointMoved, encoderFrozen);
                if (dip.equals("release")) dipSeen = true;
                if (state == State.FEED_ONE_BALL) {
                    if (sensorCleared || dipSeen || exitSeen) go(State.CONFIRM_EXIT, now);
                    else if (now - enteredAt > c.feedTimeoutSec) {
                        if (in.stageSensor) fail("fed " + c.feedTimeoutSec + " s, ball did not leave: stuck before the wheel?", now);
                        else { finishFeed(o, dip, in, now); }   // no sensor: unknown outcome, never counted as a release
                    }
                } else if (exitSeen || dipSeen && (sensorCleared || !in.stageSensor) || now - enteredAt > c.confirmWindowSec) {
                    finishFeed(o, dip, in, now);
                }
                break;
            }
            case RECOVER_RPM:
                if (stable || burstWindow && burstBand) go(State.PREPARE_NEXT_BALL, now);
                else if (now - enteredAt > c.recoverTimeoutSec) fail("flywheel did not recover after the shot", now);
                break;
            case PREPARE_NEXT_BALL:
                latched = null;
                votes = 0;
                if (in.stageSensor && in.ballAtStage && now - enteredAt > c.stageSettleSec) go(State.STAGE_BALL, now);
                else if (!in.stageSensor) go(shootReq && (in.knownBalls != 0 || manualReq) ? State.IDENTIFY_BALL : State.IDLE, now);
                else if (!shootReq && !in.collect) go(State.IDLE, now);
                else if (now - enteredAt > c.prepareNextTimeoutSec) go(in.collect ? State.LOAD : State.IDLE, now);
                break;
            case FAULT:
                if (!in.estop && !in.jamFault && !shootReq) { fault = ""; go(State.IDLE, now); }
                break;
            default: break;
        }

        // Unexpected contact: rpm falls while NOT feeding and the setpoint did not move.
        if (!(state == State.IDENTIFY_BALL || state == State.PREPARE_SHOT)) warning = state == State.FAULT ? warning : "";
        if (stableBefore && Double.isFinite(in.rpm) && !setpointMoved && (state == State.PREPARE_SHOT || state == State.VERIFY_READINESS)
                && Math.abs(in.rpm) < in.targetRpm * (1 - c.shotDropFraction)) {
            warning = "rpm dropped without feeding: ball touching the wheel?";
            if (!dedicated) backoffUntil = now + c.legacyBackoffSec;
        }
        stableBefore = stable;

        // ---------------------------------------------------------------- outputs
        o.state = state;
        boolean shooting = state == State.FEED_ONE_BALL || state == State.CONFIRM_EXIT;
        o.manual = manualShot && shooting;
        o.ball = latched != null ? latched : in.stageSensor && in.sensedType != null ? in.sensedType : in.fallbackExplicit ? in.fallbackType : null;
        o.freezeShotSettings = shooting || state == State.VERIFY_READINESS && o.waitingFor.isEmpty();
        // Pollen: open (LOAD) while it travels and after a shot; squeezed once staged + identified.
        boolean holdingPollen = latched == BallType.POLLEN && (state == State.PREPARE_SHOT || state == State.VERIFY_READINESS || shooting || state == State.RECOVER_RPM);
        o.compressionShoot = holdingPollen;
        o.flywheelOn = !in.estop && (state != State.FAULT || !fault.equals("EMERGENCY STOP")) && (in.flywheelEnabled || shootReq);

        double intake = 0, transfer = 0, feeder = 0;
        boolean staged = in.stageSensor && in.ballAtStage;
        boolean releaseOn = shooting && (Double.isNaN(clearedAt) || now - clearedAt < c.feedAfterClearSec) && !(state == State.CONFIRM_EXIT && Double.isNaN(clearedAt) && dipSeen);
        if (in.estop) { /* everything off: e-stop overrides eject, back-off and jam recovery */ }
        else if (in.eject) { intake = -1; transfer = -1; feeder = dedicated && feederPresent ? -1 : 0; }
        else if (state == State.FAULT) { intake = in.collect && !in.jamFault ? 1 : 0; }
        else {
            if (in.collect) intake = 1;
            if (dedicated) {
                // Transfer brings balls up to the stage and stops; the feeder alone releases. During a feed the
                // transfer is still, so the following ball is not pushed in behind it.
                if (!shooting && (in.collect || state == State.PREPARE_NEXT_BALL || state == State.LOAD) && !staged && !o.ballPathFault) transfer = 1;
                if (feederPresent) feeder = releaseOn ? 1 : (staged ? -c.feederHoldPower : 0);
            } else {
                // Integrated: the transfer is the feeder. It lifts until the sensor sees a ball, then waits for the shot.
                if (releaseOn) transfer = 1;
                else if (!shooting && (in.collect || state == State.PREPARE_NEXT_BALL) && !staged && !(!in.stageSensor && in.flywheelEnabled)) transfer = 1;
                if (releaseOn) intake = Math.max(intake, 1);
            }
            if (now < backoffUntil && !shooting) { transfer = -1; if (!dedicated) intake = 0; }
        }
        o.intake = intake; o.transfer = transfer; o.feeder = feeder;
        o.ready = state == State.VERIFY_READINESS && o.waitingFor.isEmpty()
                || state == State.PREPARE_SHOT && blockers(in, stable, encoderFrozen, ballStaged || latched != null, o.ballPathFault).isEmpty();
        o.ballState = ballState(in, o, staged);
        o.status = describe(in, o, arch);
        return o;
    }

    private void latch(BallType t, boolean explicit) { latched = t; latchedExplicit = explicit; }

    private void finishFeed(Output o, String dip, Input in, double now) {
        Evidence e = exitSeen ? Evidence.EXIT_CONFIRMED : sensorCleared && dipSeen ? Evidence.RELEASE_PROBABLE
                : dipSeen ? Evidence.RPM_DIP : sensorCleared ? Evidence.STAGE_CLEARED : Evidence.FEED_COMMANDED;
        lastEvidenceLevel = e;
        o.evidence = e;
        if (e == Evidence.FEED_COMMANDED) {
            unconfirmed++;
            o.feedNoEvidence = true;
            lastEvidence = "NO release evidence (" + dip + "): not counted";
        } else {
            shots++;
            o.shotReleased = true;
            lastReleaseAt = now;
            lastReleaseType = latched;
            lastEvidence = (exitSeen ? "exit sensor" : sensorCleared ? "ball left stage" : "")
                    + (dipSeen ? ((exitSeen || sensorCleared) ? " + " : "") + String.format(Locale.US, "rpm dip %.0f%%", 100 * (feedRpm - minRpm) / Math.max(1, feedRpm)) : "");
        }
        o.releaseEvidence = lastEvidence;
        go(State.RECOVER_RPM, now);
    }

    private BallState ballState(Input in, Output o, boolean staged) {
        switch (state) {
            case FAULT: return in.jamFault ? BallState.JAM : BallState.FAULT;
            case FEED_ONE_BALL: return BallState.COMMITTED;
            case CONFIRM_EXIT: return exitSeen ? BallState.EXIT_CONFIRMED : BallState.RELEASED_PROBABLE;
            case RECOVER_RPM: return lastEvidenceLevel == Evidence.EXIT_CONFIRMED ? BallState.EXIT_CONFIRMED
                    : lastEvidenceLevel == Evidence.FEED_COMMANDED ? BallState.UNKNOWN : BallState.RELEASED_PROBABLE;
            case VERIFY_READINESS: return o.waitingFor.isEmpty() ? BallState.READY : BallState.PREPARED;
            case PREPARE_SHOT: return latched == null ? BallState.UNKNOWN : BallState.PREPARED;
            case IDENTIFY_BALL: return in.stageSensor ? BallState.STAGED : BallState.UNKNOWN;
            case STAGE_BALL: return BallState.STAGED;
            case LOAD: return in.stageSensor ? BallState.COLLECTING : BallState.UNKNOWN;
            case PREPARE_NEXT_BALL: return staged ? BallState.STAGED : BallState.IN_TRANSIT;
            default: return staged ? BallState.STAGED : in.knownBalls > 0 ? BallState.IN_TRANSIT : in.knownBalls < 0 && !in.stageSensor ? BallState.UNKNOWN : BallState.EMPTY;
        }
    }

    private String blockers(Input in, boolean stable, boolean encoderFrozen, boolean ballStaged, boolean ballPathFault) {
        if (in.estop) return "e-stop";
        if (in.jamFault) return "jam";
        if (ballPathFault) return "ball path: feeder configured but missing (no silent switch)";
        if (cancelled) return "cancelled: let go of shoot";
        boolean manual = !in.autoShoot && in.manualShoot;
        if (!ballStaged) return in.stageSensor ? "no ball staged" : "no ball possession evidence (known count 0/unknown)";
        if (latched == null && !manual) return "ball type unknown: pick it (D-pad right) or manual shot";
        if (latched != null && !latchedExplicit && !manual) return "ball type unknown: pick it (D-pad right) or manual shot";
        if (!in.flywheelEnabled && !(in.autoShoot || in.manualShoot)) return "flywheel off";
        if (encoderFrozen) return "flywheel encoder frozen";
        if (!stable) return "flywheel not at speed";
        if (in.compCalibrated && !in.compReady) return "compression moving";
        if (!in.compCalibrated && !manual) return "compression not calibrated (manual shot only)";
        if (in.compCalibrated && in.compSetFor != null && latched != null && in.compSetFor != latched) return "compression set for " + in.compSetFor + ", ball is " + latched;
        if (!in.hoodCalibrated && !manual) return "hood not calibrated (manual shot only)";
        if (!in.hoodReady) return "hood moving";
        if (!manual && !in.aimOk) return in.aimWhy == null || in.aimWhy.isEmpty() ? "aim not ready" : in.aimWhy;
        return "";
    }

    /** Why the rpm fell, if it did: "release", or the other explanation. */
    private String classifyDip(Input in, boolean setpointMoved, boolean encoderFrozen) {
        if (in.externalSpeedReady != null && !Double.isFinite(in.rpm)) return "no rpm reading (open loop)";
        if (encoderFrozen || !Double.isFinite(in.rpm) || !Double.isFinite(feedRpm)) return "encoder fault";
        double drop = (feedRpm - minRpm) / Math.max(1, feedRpm);
        if (drop < c.shotDropFraction) return "no dip";
        if (Math.abs(in.targetRpm - feedTarget) > c.setpointChangeFraction * Math.max(1, feedTarget) || setpointMoved) return "setpoint changed";
        if (Double.isFinite(feedBattery) && Double.isFinite(in.batteryVolts) && feedBattery - in.batteryVolts > c.batterySagVolts) return "battery sag";
        if (drop > c.stallDropFraction && Math.abs(in.rpm) <= minRpm * 1.05) return "wheel stall/jam";
        return "release";
    }

    private void fail(String why, double now) { fault = why; go(State.FAULT, now); }

    private void go(State s, double now) {
        if (s == state) return;
        state = s;
        enteredAt = now;
        if (s != State.IDENTIFY_BALL) { votes = 0; voteType = null; }
    }

    private String describe(Input in, Output o, Architecture arch) {
        String s = state + (o.ball != null ? " " + o.ball : latched == null && state.ordinal() >= State.PREPARE_SHOT.ordinal() && state != State.FAULT ? " TYPE?" : "");
        if (state == State.FAULT) return s + " (" + fault + "): let go of shoot to reset";
        if (o.manual) s += " MANUAL";
        if (bursting && (state == State.FEED_ONE_BALL || state == State.CONFIRM_EXIT)) s += " BURST";
        if (!o.waitingFor.isEmpty()) s += " | waiting: " + o.waitingFor;
        if (o.ballPathFault) s += " | BALL PATH FAULT: feeder missing";
        else if (arch == Architecture.INTEGRATED_TRANSFER) s += " | transfer feeds";
        if (!warning.isEmpty()) s += " | " + warning;
        return s + String.format(Locale.US, " | released %d%s%s", shots, unconfirmed > 0 ? " (+" + unconfirmed + " unconfirmed)" : "",
                lastEvidence.isEmpty() ? "" : " (last: " + lastEvidence + ")");
    }
}
