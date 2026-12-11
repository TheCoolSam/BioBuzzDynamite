package org.firstinspires.ftc.teamcode.turret;

/**
 * Closed loop for the CONTINUOUS (CR) turret pinion: turns a target angle and the MEASURED angle (AndyMark encoder)
 * into a CR power. Pure logic, degrees, + = left.
 *
 * <p>Safety, every loop:
 * <ul>
 *   <li>No trusted angle or no target: power 0 (a CR servo never "holds" by itself, it just stops pushing).</li>
 *   <li>At or past a soft limit: only power back toward the middle. Within {@link #SLOW_ZONE_DEG} of a limit the
 *       power toward it is cut in proportion, so it arrives slowly.</li>
 *   <li>Turning the WRONG WAY (pushing one way, moving the other, fast, for {@link #WRONG_WAY_SEC}): latched fault,
 *       power 0 until {@link #reset()}. That is a wrong power sign or a slipping encoder: never keep driving.</li>
 * </ul>
 */
public final class CrTurretDrive {
    public static final double SLOW_ZONE_DEG = 15, WRONG_WAY_SEC = 0.3, WRONG_WAY_DEG_PER_SEC = 20, SETTLED_DEG_PER_SEC = 8;

    public static final class Output {
        /** CR servo power, already multiplied by the calibrated power sign. */
        public double power;
        public boolean fault, onTarget;
        public String status = "";
    }

    private double wrongSince = Double.NaN;
    private boolean faulted;

    public void reset() { faulted = false; wrongSince = Double.NaN; }

    public boolean faulted() { return faulted; }

    public Output update(EncoderTurretCalibration cal, double targetDeg, double measuredDeg, double velocityDegPerSec, boolean feedbackOk, double nowSec) {
        Output o = new Output();
        if (faulted) { o.fault = true; o.status = "WRONG DIRECTION: stopped (re-run Setup 8)"; return o; }
        if (cal == null || !feedbackOk || !Double.isFinite(measuredDeg)) { o.status = "no trusted angle: stopped"; return o; }
        if (!Double.isFinite(targetDeg)) { o.status = "no target: stopped"; return o; }
        double vel = Double.isFinite(velocityDegPerSec) ? velocityDegPerSec : 0;
        // Battery on the turret: the saved soft limits are used only inside the hard cap.
        double lo = Math.max(cal.minDeg, -TurretCap.deg()), hi = Math.min(cal.maxDeg, TurretCap.deg());
        double target = Math.max(lo, Math.min(hi, targetDeg));
        double err = target - measuredDeg;
        if (Math.abs(err) <= cal.toleranceDeg && Math.abs(vel) < SETTLED_DEG_PER_SEC) {
            wrongSince = Double.NaN;
            o.onTarget = true;
            o.status = "on target";
            return o;
        }
        double u = cal.kP * err - cal.kD * vel;
        if (Math.abs(err) > cal.toleranceDeg && u != 0) u += Math.signum(u) * cal.minPower;
        // Soft limits: never push further out; slow down when close.
        double room = u > 0 ? hi - measuredDeg : measuredDeg - lo;
        double cap = cal.maxPower;
        if (room <= 0) cap = 0;
        else if (room < SLOW_ZONE_DEG) cap = Math.max(Math.min(cal.maxPower, cal.minPower + 0.02), cal.maxPower * room / SLOW_ZONE_DEG);
        u = Math.max(-cap, Math.min(cap, u));
        // Wrong way: pushing clearly one way while moving fast the other way.
        if (Math.abs(u) > cal.minPower + 0.05 && vel * Math.signum(u) < -WRONG_WAY_DEG_PER_SEC) {
            if (Double.isNaN(wrongSince)) wrongSince = nowSec;
            if (nowSec - wrongSince >= WRONG_WAY_SEC) {
                faulted = true;
                o.fault = true;
                o.status = "WRONG DIRECTION: stopped (re-run Setup 8)";
                return o;
            }
        } else wrongSince = Double.NaN;
        o.power = u * cal.powerSign;
        o.status = room <= 0 ? "AT LIMIT" : cap < cal.maxPower ? "near limit (slow)" : "moving";
        return o;
    }
}
