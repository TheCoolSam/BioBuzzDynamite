package org.firstinspires.ftc.teamcode.robot;

import java.util.Locale;

/**
 * Transfer jam detection and a BOUNDED recovery. Pure logic.
 *
 * <p>Signals (the drive and transfer motors have no encoders, so no speed):
 * <ul>
 *   <li>Motor current, read by the hub without an encoder. Only used once a stall threshold has been measured
 *       ({@link Config#stallAmps}; NaN = not measured = this check off).</li>
 *   <li>The ball sensor: while feeding, a ball should leave the sensor within {@link Config#feedClearSec}.</li>
 * </ul>
 * Recovery: reverse {@link Config#reverseSec}, then forward again; at most {@link Config#maxRetries} times. After that
 * it stays FAULTED (transfer off) until the driver lets go of the button. Never an endless reverse/retry loop.
 */
public final class JamMonitor {
    public static final class Config {
        public double stallAmps = Double.NaN, stallSec = 0.3;
        public double feedClearSec = 1.0, reverseSec = 0.25;
        public int maxRetries = 2;
    }

    public enum State { OK, REVERSING, FAULT }

    private final Config c;
    private State state = State.OK;
    private double overSince = Double.NaN, ballSince = Double.NaN, reverseUntil;
    private int retries;
    private String where = "";

    public JamMonitor(Config c) { this.c = c; }

    /**
     * @param wantPower   what the transfer would run at without this monitor
     * @param amps        transfer motor current, NaN if not read
     * @param ballAtSensor sensor sees a ball (false if no sensor)
     * @param feeding     the shooter is feeding (a ball at the sensor should move on)
     * @return the power to actually use
     */
    public double update(double wantPower, double amps, boolean ballAtSensor, boolean feeding, double nowSec) {
        if (wantPower <= 0) {
            // Released or reversing on purpose: forget, and clear a fault.
            state = State.OK;
            retries = 0;
            overSince = ballSince = Double.NaN;
            return wantPower;
        }
        switch (state) {
            case FAULT: return 0;
            case REVERSING:
                if (nowSec < reverseUntil) return -1;
                state = State.OK;
                overSince = ballSince = Double.NaN;
                break;
            default: break;
        }
        boolean stalled = false;
        if (Double.isFinite(c.stallAmps) && Double.isFinite(amps) && amps > c.stallAmps) {
            if (Double.isNaN(overSince)) overSince = nowSec;
            stalled = nowSec - overSince > c.stallSec;
        } else overSince = Double.NaN;
        boolean notClearing = false;
        if (feeding && ballAtSensor) {
            if (Double.isNaN(ballSince)) ballSince = nowSec;
            notClearing = nowSec - ballSince > c.feedClearSec;
        } else ballSince = Double.NaN;
        if (stalled || notClearing) {
            where = notClearing ? "ball stuck at the sensor / shooter entry" : ballAtSensor ? "stall with a ball at the sensor" : "stall between intake and sensor";
            if (retries >= c.maxRetries) { state = State.FAULT; return 0; }
            retries++;
            state = State.REVERSING;
            reverseUntil = nowSec + c.reverseSec;
            return -1;
        }
        return wantPower;
    }

    public State state() { return state; }

    public String describe() {
        return state == State.OK && retries == 0 ? "ok" : String.format(Locale.US, "%s (%s), retries %d/%d%s", state, where, retries, c.maxRetries,
                state == State.FAULT ? ": transfer off, let go of the button to reset" : "");
    }
}
