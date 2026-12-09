package org.firstinspires.ftc.teamcode.scoring;

import java.util.Locale;

/**
 * M4: the last check before a ball is fed. Pure logic. It ADDS to the checks the turret and the sequencer already
 * make (fresh own-alliance target, aim error within tolerance, flywheel at speed, hood, compression, jam, e-stop).
 *
 * <ul>
 *   <li><b>Automatic shot, stationary</b> (or moving shots OFF): nothing extra. Saturday's shooting is unchanged.</li>
 *   <li><b>Automatic shot while moving, moving shots ON</b>: the robot position must be trusted, the target must be a
 *       fresh camera sighting, the robot must not be speeding up / braking / changing turn rate hard (a steady speed is
 *       predictable, an acceleration is not), and the camera's bearing to the HIVE must agree with where odometry
 *       says it should be (a gross check that catches a flipped heading or turret sign).</li>
 *   <li><b>Manual shot</b> (Square, driver 2 R1): fires without a target by design (vision down). It is refused only when
 *       the camera DOES see our HIVE right now and the turret points more than {@link Config#manualWrongWayDeg} away
 *       from it: that shot can only go somewhere it should not.</li>
 * </ul>
 */
public final class FireGate {
    public static final class Config {
        /** Moving shots ON (Setup 9). OFF = the moving checks below are not used (and moving shots stay as Phase 3). */
        public boolean movingShots;
        /** Largest robot acceleration for a moving shot, in/s^2 (field frame, filtered). */
        public double maxAccelInPerSec2 = 30;
        /** Largest change of turn rate for a moving shot, deg/s^2. */
        public double maxYawAccelDegPerSec2 = 180;
        /** Moving shots need a camera sighting at most this old, s. */
        public double maxTargetAgeSec = 0.25;
        /** Camera bearing vs odometry-predicted bearing to the HIVE: refuse above this, deg (0 = check off). */
        public double agreeDeg = 20;
        /** Manual-shot wrong-way guard, deg (0 = off). */
        public double manualWrongWayDeg = 30;
        /** A camera sighting this fresh counts for the manual guard, s. */
        public double manualSightingSec = 0.3;
    }

    public static final class Input {
        public boolean manual, moving, localized;
        /** Target from the camera now (not memory), its age, turret angle to the aim point (no lead), deg + left. */
        public boolean cameraTarget;
        public double targetAgeSec = Double.NaN, targetBearingDeg = Double.NaN;
        /** Odometry-predicted turret angle to the HIVE (world model), deg + left; NaN if unknown. */
        public double predictedBearingDeg = Double.NaN;
        /** Measured turret angle, deg + left (NaN = unknown). */
        public double turretDeg = Double.NaN;
        public double accelInPerSec2, yawAccelDegPerSec2;
    }

    public static final class Output {
        public boolean ok = true;
        public String why = "";
        /** The manual shot was refused by the wrong-way guard (telemetry / log). */
        public boolean wrongWay;
    }

    private final Config c;

    public FireGate(Config c) { this.c = c; }

    public Config config() { return c; }

    public Output check(Input in) {
        Output o = new Output();
        if (in.manual) {
            if (c.manualWrongWayDeg > 0 && in.cameraTarget && in.targetAgeSec <= c.manualSightingSec
                    && Double.isFinite(in.targetBearingDeg) && Double.isFinite(in.turretDeg)) {
                double off = wrap(in.turretDeg - in.targetBearingDeg);
                if (Math.abs(off) > c.manualWrongWayDeg) {
                    o.ok = false; o.wrongWay = true;
                    o.why = String.format(Locale.US, "WRONG WAY: turret points %.0f deg %s of your HIVE", Math.abs(off), off > 0 ? "left" : "right");
                }
            }
            return o;
        }
        if (!c.movingShots || !in.moving) return o;
        if (!in.localized) return no(o, "moving shot needs Pinpoint (pods checked)");
        if (!in.cameraTarget || !(in.targetAgeSec <= c.maxTargetAgeSec)) return no(o, "moving shot needs a fresh camera view of the HIVE");
        if (!(Math.abs(in.accelInPerSec2) <= c.maxAccelInPerSec2))
            return no(o, String.format(Locale.US, "speeding up/braking (%.0f in/s2): hold a steady speed", in.accelInPerSec2));
        if (!(Math.abs(in.yawAccelDegPerSec2) <= c.maxYawAccelDegPerSec2))
            return no(o, String.format(Locale.US, "turn rate changing (%.0f deg/s2): turn steadily", in.yawAccelDegPerSec2));
        if (c.agreeDeg > 0 && Double.isFinite(in.predictedBearingDeg) && Double.isFinite(in.targetBearingDeg)) {
            double d = wrap(in.predictedBearingDeg - in.targetBearingDeg);
            if (Math.abs(d) > c.agreeDeg)
                return no(o, String.format(Locale.US, "camera and odometry disagree on the HIVE by %.0f deg: check heading/turret direction", Math.abs(d)));
        }
        return o;
    }

    private static Output no(Output o, String why) { o.ok = false; o.why = why; return o; }

    static double wrap(double deg) { return deg - 360 * Math.round(deg / 360); }

    /**
     * Robot acceleration and turn-rate change from Pinpoint speeds, filtered. Pure logic. Computed in the field frame,
     * so turning in place while driving straight across the field does not count as acceleration; curving does (it
     * really changes the ball's velocity).
     */
    public static final class Motion {
        /** Filter time constant, s. */
        public double tauSec = 0.12;
        private double lastSec = Double.NaN, lastVx, lastVy, lastYaw;
        private double ax, ay, yawAccel;
        private double vx, vy, speed;

        /** @param vForward, vLeft robot-frame speeds, in/s; headingDeg field heading (+ left); yawRate deg/s + left */
        public void update(double nowSec, double vForward, double vLeft, double headingDeg, double yawRateDegPerSec) {
            double h = Double.isFinite(headingDeg) ? Math.toRadians(headingDeg) : 0;
            double fx = vForward * Math.cos(h) - vLeft * Math.sin(h), fy = vForward * Math.sin(h) + vLeft * Math.cos(h);
            if (!Double.isFinite(fx) || !Double.isFinite(fy)) { fx = 0; fy = 0; }
            double yaw = Double.isFinite(yawRateDegPerSec) ? yawRateDegPerSec : 0;
            double dt = nowSec - lastSec;
            if (dt > 1e-3 && dt < 0.3) {
                double k = Math.min(1, dt / tauSec);
                ax += k * ((fx - lastVx) / dt - ax);
                ay += k * ((fy - lastVy) / dt - ay);
                yawAccel += k * ((yaw - lastYaw) / dt - yawAccel);
            } else { ax = ay = yawAccel = 0; }
            lastSec = nowSec; lastVx = fx; lastVy = fy; lastYaw = yaw;
            vx = fx; vy = fy; speed = Math.hypot(fx, fy);
        }

        public double accel() { return Math.hypot(ax, ay); }
        public double yawAccel() { return yawAccel; }
        public double speed() { return speed; }
        public double fieldVx() { return vx; }
        public double fieldVy() { return vy; }
    }
}
