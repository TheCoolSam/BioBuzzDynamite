package org.firstinspires.ftc.teamcode.setup;

import org.firstinspires.ftc.teamcode.robot.BasicDrive;

/**
 * Slow robot-centric driving for setup screens (Setup 8), so the robot can be driven between shot spots instead of
 * pushed. Pure logic: sticks in, four powers out (FL, BL, FR, BR, same order and signs as the match TeleOp).
 * Left stick drives, right stick X turns. Capped low; LT held = finer still. Never used by the match code.
 */
public final class TuningDrive {
    public static final class Config {
        /** Top power with the sticks fully over. Match TeleOp allows 1.0. */
        public double maxPower = 0.35;
        /** Top power with the left trigger held. */
        public double fineMaxPower = 0.15;
        /** Turning share of the cap (turns feel faster than strafing). */
        public double turnScale = 0.7;
        public double deadband = 0.08;
        /** Robot speed (in/s) below which it counts as still for a shot. */
        public double stillInPerSec = 2.0;
        /** Sticks must have been centred this long before a shot. */
        public double settleSec = 0.5;
    }

    private final Config c;
    private double lastActiveSec = Double.NEGATIVE_INFINITY;

    public TuningDrive(Config c) { this.c = c; }

    public Config config() { return c; }

    private double db(double v) { return Double.isFinite(v) && Math.abs(v) > c.deadband ? v : 0; }

    /** True if any drive stick is past the deadband. */
    public boolean sticksActive(double lx, double ly, double rx) { return db(lx) != 0 || db(ly) != 0 || db(rx) != 0; }

    /**
     * Powers for the four drive motors, FL BL FR BR. All zero when {@code enabled} is false (e-stop, mid-shot, waiting
     * for the call) or the sticks are centred.
     */
    public double[] powers(double lx, double ly, double rx, boolean fine, boolean enabled, double nowSec) {
        double[] zero = {0, 0, 0, 0};
        if (sticksActive(lx, ly, rx)) lastActiveSec = nowSec;
        if (!enabled) return zero;
        double x = clip(db(lx)), y = clip(-db(ly)), turn = clip(-db(rx) * c.turnScale);
        if (x == 0 && y == 0 && turn == 0) return zero;
        double cap = Math.max(0.0, Math.min(1.0, fine ? c.fineMaxPower : c.maxPower));
        if (cap <= 0) return zero;
        double[] p = BasicDrive.powers(x, y, turn, cap);
        return p == null ? zero : p;
    }

    /**
     * Still enough to take a stationary trial: sticks centred for {@link Config#settleSec} and, when odometry gives a
     * speed, below {@link Config#stillInPerSec}.
     */
    public boolean still(double nowSec, double speedInPerSec) {
        if (nowSec - lastActiveSec < c.settleSec) return false;
        return !Double.isFinite(speedInPerSec) || speedInPerSec <= c.stillInPerSec;
    }

    private static double clip(double v) { return Math.max(-1, Math.min(1, v)); }
}
