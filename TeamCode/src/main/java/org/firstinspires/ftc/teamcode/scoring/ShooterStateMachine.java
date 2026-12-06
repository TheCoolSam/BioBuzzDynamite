package org.firstinspires.ftc.teamcode.scoring;

import java.util.Locale;

/**
 * The shooter as one state machine (one flywheel). Pure logic; TeleOp and auto both use it. It decides when the
 * transfer may push a ball into the flywheel; nothing else may (except the driver's explicit override, which the
 * OpMode shows as OVERRIDE).
 *
 * <pre>
 * OFF -> SPINNING_UP -> AT_SPEED -> READY -> FEEDING -> (shot seen) RECOVERING -> READY ...
 *                  \_ timeout -> FAULT        \_ no shot seen in time -> FAULT
 * </pre>
 * <ul>
 *   <li>READY needs measured rpm within {@link Config#tolerance} for {@link Config#settleSec} AND compression ready.</li>
 *   <li>A shot is seen as an rpm drop of {@link Config#shotDropFraction} below target while feeding; then feeding stops
 *       until the wheel has recovered, so balls are never fed into a slow wheel.</li>
 *   <li>PRELOAD: when spin-up starts with a ball possibly against the wheel, the transfer backs off for
 *       {@link Config#backoffSec} so the wheel can spin up without the ball loading it. Whether that is enough
 *       depends on the ball path (see the report): it is a control-side mitigation, not a mechanical fix.</li>
 *   <li>FAULT stops feeding. It clears when the driver lets go of fire (no endless retry).</li>
 * </ul>
 */
public final class ShooterStateMachine {
    public enum State { OFF, SPINNING_UP, AT_SPEED, READY, FEEDING, RECOVERING, FAULT }

    public static final class Config {
        public double tolerance = 0.04, settleSec = 0.15, spinupTimeoutSec = 5.0;
        public double shotDropFraction = 0.06, feedTimeoutSec = 1.2, recoverTimeoutSec = 3.0;
        /** Transfer reverse time when spin-up starts; 0 = off. */
        public double backoffSec = 0.15;
    }

    public static final class Output {
        public State state;
        /** Run the flywheel at the target. */
        public boolean flywheelOn;
        /** Transfer: +1 feed, -1 back off, 0 leave it to the intake logic. */
        public int transfer;
        /** Transfer must not run forward now (a ball could reach a wheel that is not ready). */
        public boolean holdTransfer;
        public boolean justBecameReady, shotSeen;
        public String fault = "";
    }

    private final Config c;
    private State state = State.OFF;
    private double enteredAt, inTolSince = Double.NaN, backoffUntil = Double.NEGATIVE_INFINITY;
    private int shots;
    private String fault = "";

    public ShooterStateMachine(Config c) { this.c = c; }

    public State state() { return state; }
    public int shots() { return shots; }

    /**
     * @param enabled           the flywheel should run
     * @param fire              the driver (or the auto) wants to shoot now
     * @param rpm               measured flywheel rpm (NaN = no encoder: never READY)
     * @param targetRpm         wanted rpm
     * @param compressionReady  compression at its setting (estimated is fine, it says so elsewhere)
     * @param ballMayBeStaged   a ball may be against the wheel (sensor sees one, or no sensor)
     */
    public Output update(boolean enabled, boolean fire, double rpm, double targetRpm, boolean compressionReady,
                         boolean ballMayBeStaged, double nowSec) {
        Output o = new Output();
        boolean inTol = Double.isFinite(rpm) && targetRpm > 0 && Math.abs(Math.abs(rpm) - targetRpm) <= c.tolerance * targetRpm;
        if (inTol) { if (Double.isNaN(inTolSince)) inTolSince = nowSec; } else inTolSince = Double.NaN;
        boolean settled = inTol && nowSec - inTolSince >= c.settleSec;

        if (!enabled) go(State.OFF, nowSec);
        switch (state) {
            case OFF:
                if (enabled) {
                    go(State.SPINNING_UP, nowSec);
                    if (ballMayBeStaged && c.backoffSec > 0) backoffUntil = nowSec + c.backoffSec;
                }
                break;
            case SPINNING_UP:
                if (inTol) go(State.AT_SPEED, nowSec);
                else if (nowSec - enteredAt > c.spinupTimeoutSec) fault("flywheel never reached " + Math.round(targetRpm) + " rpm", nowSec);
                break;
            case AT_SPEED:
                if (!inTol) go(State.SPINNING_UP, nowSec);
                else if (settled && compressionReady) { go(State.READY, nowSec); o.justBecameReady = true; }
                break;
            case READY:
                if (!inTol) go(State.SPINNING_UP, nowSec);
                else if (!compressionReady) go(State.AT_SPEED, nowSec);
                else if (fire) go(State.FEEDING, nowSec);
                break;
            case FEEDING:
                if (Double.isFinite(rpm) && Math.abs(rpm) < targetRpm * (1 - c.shotDropFraction)) {
                    shots++;
                    o.shotSeen = true;
                    go(State.RECOVERING, nowSec);
                } else if (!fire) go(State.READY, nowSec);
                else if (nowSec - enteredAt > c.feedTimeoutSec) fault("fed " + c.feedTimeoutSec + " s and no shot seen: ball stuck before the wheel?", nowSec);
                break;
            case RECOVERING:
                if (settled && compressionReady) { go(State.READY, nowSec); o.justBecameReady = true; }
                else if (nowSec - enteredAt > c.recoverTimeoutSec) fault("flywheel did not recover after the shot", nowSec);
                break;
            case FAULT:
                if (!fire) go(enabled ? State.SPINNING_UP : State.OFF, nowSec);
                break;
            default:
                break;
        }
        o.state = state;
        o.flywheelOn = state != State.OFF;
        o.fault = fault;
        if (nowSec < backoffUntil && state != State.OFF) o.transfer = -1;
        else if (state == State.FEEDING) o.transfer = 1;
        o.holdTransfer = state != State.OFF && state != State.FEEDING;
        return o;
    }

    private void go(State s, double now) {
        if (s == state) return;
        if (s != State.FAULT) fault = "";
        state = s;
        enteredAt = now;
    }

    private void fault(String why, double now) { go(State.FAULT, now); fault = why; }

    public String describe() {
        return String.format(Locale.US, "%s%s | shots %d", state, fault.isEmpty() ? "" : " (" + fault + ")", shots);
    }
}
