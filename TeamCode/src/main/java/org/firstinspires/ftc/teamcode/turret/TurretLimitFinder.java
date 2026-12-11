package org.firstinspires.ftc.teamcode.turret;

import java.util.Locale;

/**
 * Finds one turret travel end by itself (Setup 4b LIMITS, robot on blocks). Pure logic.
 *
 * <p>While the driver HOLDS the creep button the turret creeps outward at about {@link Config#creepDegPerSec}: the
 * power starts at the friction value and only climbs while the turret is slower than that. It stops by itself when
 * <ul>
 *   <li>the angle stops changing although the power is up (a hard stop or a cable that is tight): STALL, the end is
 *       where it stopped, less {@link Config#settleDeg}; then it backs off a few degrees;</li>
 *   <li>it reaches {@link Config#hardCapDeg} (never toward the rear sector): CAPPED, the end is the cap;</li>
 *   <li>it never moves although the power is at the maximum: NOT_MOVING (nothing is saved).</li>
 * </ul>
 * Letting go of the button cuts the power at once (the finder waits; holding again carries on). The match code then
 * keeps {@link TurretSetup#LIMIT_MARGIN_DEG} inside the saved ends.
 */
public final class TurretLimitFinder {
    public enum State { IDLE, CREEP, BACK_OFF, FOUND, CAPPED, NOT_MOVING }

    public static final class Config {
        public double creepDegPerSec = 12;
        /** Power above the friction value at the start, and the most it ever uses (above neutral). */
        public double startExtra = 0.02, maxPower = 0.35;
        /** How fast the power climbs while the turret is too slow, per second. */
        public double rampPerSec = 0.15;
        /** Slower than this (deg/s) for {@link #stallSec} with the power up = stalled. */
        public double stallDegPerSec = 1.5, stallSec = 0.45;
        /** It must have moved this far before a stop counts as an end (so a sticky start is not an "end"). */
        public double minTravelDeg = 4;
        /** Never past this, deg either way (the rear sector is never crossed). */
        public double hardCapDeg = 130;
        /** The end is saved this far inside where it stalled (the parts compress under power). */
        public double settleDeg = 1.5;
        public double backOffDeg = 4, backOffPower = 0.12, backOffSec = 1.0;
        /** Speed filter, s. */
        public double tauSec = 0.08;
    }

    private final Config c;
    private State state = State.IDLE;
    private int dir;
    private double friction, power, startDeg, reachedDeg, slowSince = Double.NaN, lastDeg = Double.NaN, lastSec = Double.NaN, speed;
    private double backOffStartSec, endDeg = Double.NaN;
    private String why = "";

    public TurretLimitFinder(Config c) { this.c = c; }

    /**
     * @param direction +1 = LEFT (positive angles), -1 = RIGHT
     * @param frictionPower the power that just starts the turret (Setup 4b NEUTRAL), without the neutral offset
     */
    public void start(int direction, double angleDeg, double frictionPower, double now) {
        dir = direction >= 0 ? 1 : -1;
        friction = Double.isFinite(frictionPower) ? Math.max(0, Math.min(c.maxPower, Math.abs(frictionPower))) : 0.05;
        power = Math.min(c.maxPower, friction + c.startExtra);
        startDeg = angleDeg; reachedDeg = angleDeg;
        slowSince = Double.NaN; lastDeg = angleDeg; lastSec = now; speed = 0;
        endDeg = Double.NaN; why = "";
        state = State.CREEP;
    }

    public void abort() { state = State.IDLE; }

    /**
     * @param held the creep button is held (letting go = power off at once)
     * @return the power to add to the neutral offset (signed: + = LEFT)
     */
    public double update(double now, double angleDeg, boolean held) {
        if (state != State.CREEP && state != State.BACK_OFF) return 0;
        if (!Double.isFinite(angleDeg)) { state = State.NOT_MOVING; why = "turret angle lost"; return 0; }
        double dt = now - lastSec;
        if (dt > 1e-3 && Double.isFinite(lastDeg)) speed += Math.min(1, dt / c.tauSec) * ((angleDeg - lastDeg) / dt - speed);
        lastDeg = angleDeg; lastSec = now;
        if (state == State.BACK_OFF) {
            boolean back = dir * (reachedDeg - angleDeg) >= c.backOffDeg || now - backOffStartSec >= c.backOffSec;
            if (back || !held) { state = State.FOUND; return 0; }
            return -dir * c.backOffPower;
        }
        double cap = Math.min(c.hardCapDeg, TurretCap.deg());
        if (dir * angleDeg >= cap) {
            state = State.CAPPED; endDeg = dir * cap;
            why = String.format(Locale.US, "no stop found before %.0f deg (turret cap): the end is set there", cap);
            return 0;
        }
        if (dir * (angleDeg - reachedDeg) > 0) reachedDeg = angleDeg;
        if (!held) { slowSince = Double.NaN; return 0; }
        double outward = dir * speed;
        if (outward < c.creepDegPerSec) power = Math.min(c.maxPower, power + c.rampPerSec * Math.max(0, Math.min(dt, 0.1)));
        else if (outward > 1.5 * c.creepDegPerSec) power = Math.max(friction * 0.5, power - c.rampPerSec * Math.max(0, Math.min(dt, 0.1)));
        boolean slow = outward < c.stallDegPerSec;
        boolean pushing = power >= Math.min(c.maxPower, friction + 0.05);
        if (slow && pushing) { if (Double.isNaN(slowSince)) slowSince = now; } else slowSince = Double.NaN;
        if (Double.isFinite(slowSince) && now - slowSince >= c.stallSec) {
            if (dir * (reachedDeg - startDeg) < c.minTravelDeg && power >= c.maxPower - 1e-9) {
                state = State.NOT_MOVING;
                why = "it did not move at full creep power: at the end already, or check the servo";
                return 0;
            }
            if (dir * (reachedDeg - startDeg) >= c.minTravelDeg) {
                endDeg = reachedDeg - dir * c.settleDeg;
                why = String.format(Locale.US, "stopped by itself at %.1f deg", reachedDeg);
                state = State.BACK_OFF; backOffStartSec = now;
                return -dir * c.backOffPower;
            }
        }
        return dir * power;
    }

    public State state() { return state; }
    public boolean running() { return state == State.CREEP || state == State.BACK_OFF; }
    /** The end to save (deg, + LEFT), NaN until FOUND or CAPPED. */
    public double end() { return state == State.FOUND || state == State.CAPPED ? endDeg : Double.NaN; }
    public int direction() { return dir; }
    public double speedDegPerSec() { return speed; }
    public double power() { return power; }
    public String why() { return why; }

    public String describe() {
        switch (state) {
            case CREEP: return String.format(Locale.US, "creeping %s: %.0f deg/s, power %.2f", dir > 0 ? "LEFT" : "RIGHT", speed, power);
            case BACK_OFF: return "found the end, backing off";
            case FOUND: case CAPPED: return String.format(Locale.US, "%s end %.1f deg (%s)", dir > 0 ? "LEFT" : "RIGHT", endDeg, why);
            case NOT_MOVING: return "NOT MOVING: " + why;
            default: return "idle";
        }
    }
}
