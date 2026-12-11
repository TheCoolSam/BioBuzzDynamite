package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.match.AllianceColor;
import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.robot.JamMonitor;
import org.firstinspires.ftc.teamcode.scoring.CompressionController;
import org.firstinspires.ftc.teamcode.scoring.ShooterStateMachine;
import org.firstinspires.ftc.teamcode.turret.CrTurretDrive;
import org.firstinspires.ftc.teamcode.turret.EncoderTurretCalibration;
import org.firstinspires.ftc.teamcode.turret.PositionalTurretController;
import org.firstinspires.ftc.teamcode.turret.PositionalTurretFeedback;
import org.firstinspires.ftc.teamcode.turret.TurretAimSolver;
import org.firstinspires.ftc.teamcode.turret.TurretFeedbackCalibration;
import org.firstinspires.ftc.teamcode.vision.hive.HiveFieldModel;
import org.firstinspires.ftc.teamcode.vision.hive.HiveTagMap;
import org.firstinspires.ftc.teamcode.vision.hive.HiveTargetSelector;
import org.firstinspires.ftc.teamcode.vision.hive.TagObservation;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Desktop checks for the Dec 2026 overhaul: turret feedback and control, aim solver and chassis assist, target
 * selection and locking, compression, shooter state machine, jam recovery. SIMULATED inputs only: none of this proves
 * the robot does it (see doc/SOFTWARE_OVERHAUL_DEC2026.md for the physical checklist).
 */
public final class OverhaulScenarios {
    private static int passed;

    private static void check(boolean ok, String what) {
        if (!ok) throw new AssertionError("FAILED: " + what);
        passed++;
    }

    private static void near(double a, double b, double tol, String what) {
        check(Math.abs(a - b) <= tol, what + " (" + a + " vs " + b + ")");
    }

    public static void main(String[] args) {
        // These checks cover the turret logic at its full range; the battery cap has its own suite (TurretCapScenarios).
        org.firstinspires.ftc.teamcode.turret.TurretCap.set(org.firstinspires.ftc.teamcode.turret.TurretCap.MAX_DEG);
        feedbackCalibration();
        feedback();
        controller();
        crEncoder();
        crDrive();
        solver();
        selector();
        fieldModel();
        compression();
        shooter();
        jams();
        System.out.println("OVERHAUL CHECKS PASSED (" + passed + ")");
    }

    /** A plausible table: 0.1..0.9 command, volts rising linearly 0.4..2.8 V (shape only; real numbers are measured). */
    private static TurretFeedbackCalibration cal() {
        TurretFeedbackCalibration c = new TurretFeedbackCalibration();
        for (int i = 0; i <= 8; i++) c.addPoint(0.1 + 0.1 * i, 0.4 + 0.3 * i);
        c.zeroCommand = 0.5;
        c.turretDegPerCommand = 140;   // +0.1 command = 14 deg left
        c.minDeg = -50;
        c.maxDeg = 50;
        c.verified = true;
        return c;
    }

    private static void feedbackCalibration() {
        TurretFeedbackCalibration c = cal();
        check(c.usable(), "good table is usable: " + c.problems());
        near(c.commandAtVolts(1.6), 0.5, 1e-9, "volts -> command interpolates");
        near(c.angleAtCommand(0.6), 14, 1e-9, "command -> turret angle, positive direction");
        near(c.angleAtCommand(0.4), -14, 1e-9, "command -> turret angle, negative direction");
        near(c.commandAtAngle(c.angleAtCommand(0.73)), 0.73, 1e-9, "angle <-> command round trip");
        near(c.impliedGearRatio(), 350.0 / 140, 1e-9, "gear ratio from measured scale and nominal servo range");
        check(Double.isNaN(c.commandAtVolts(3.2)), "volts beyond the table give no angle");
        TurretFeedbackCalibration back = TurretFeedbackCalibration.fromText(c.toText());
        check(back.usable() && back.verified && back.points.size() == 9, "save / load round trip keeps everything");
        near(back.commandAtVolts(2.2), c.commandAtVolts(2.2), 1e-9, "reloaded table gives the same angle");

        TurretFeedbackCalibration wrap = cal();
        wrap.points.clear();
        double[] volts = {2.6, 2.9, 3.2, 0.1, 0.4, 0.7};   // wraps inside the travel
        for (int i = 0; i < volts.length; i++) wrap.addPoint(0.2 + 0.1 * i, volts[i]);
        check(!wrap.usable() && wrap.problems().toString().contains("wraps"), "analog wrap inside the travel is refused, not unwrapped");
        TurretFeedbackCalibration flat = cal();
        flat.points.set(3, new double[]{flat.points.get(3)[0], flat.points.get(2)[1]});
        check(!flat.usable(), "a flat (unchanging) reading is refused");
        TurretFeedbackCalibration wide = cal();
        wide.maxDeg = 80;
        check(!wide.usable(), "soft limits beyond the calibrated range are refused");
        TurretFeedbackCalibration old = TurretFeedbackCalibration.fromText(c.toText().replace("revision=1", "revision=0"));
        check(!old.usable(), "an old revision is refused");
        check(!TurretFeedbackCalibration.fromText(null).usable() && !TurretFeedbackCalibration.fromText("garbage=\\u12").usable(), "missing or broken file: unusable, no exception");
    }

    private static void feedback() {
        TurretFeedbackCalibration c = cal();
        PositionalTurretFeedback f = new PositionalTurretFeedback(c, 3.3);
        double t = 0;
        f.update(1.6, t);
        check(!f.ok(), "one reading is not enough to trust the angle");
        for (int i = 0; i < 5; i++) f.update(1.6, t += 0.02);
        check(f.ok(), "healthy after consecutive good readings");
        near(f.angleDeg(), 0, 1e-9, "centre reads 0 deg");
        // Moving left at 0.3 V/s = 14 deg/s.
        for (int i = 0; i < 20; i++) f.update(1.6 + 0.006 * (i + 1), t += 0.02);
        near(f.angleDeg(), 0.12 / 0.3 * 14 * 1.0, 0.01, "moves positive (left) with rising volts");
        near(f.velocityDegPerSec(), 0.006 / 0.02 / 0.3 * 14, 1.0, "velocity from measured time steps");
        f.update(0.0, t += 0.02);
        check(!f.ok() && f.health() == PositionalTurretFeedback.Health.DISCONNECTED, "0 V = disconnected");
        check(Double.isNaN(f.angleDeg()), "no angle while faulted");
        f.update(1.72, t += 0.02);
        check(!f.ok(), "one good reading after a fault does not clear it");
        for (int i = 0; i < 5; i++) f.update(1.72, t += 0.02);
        check(f.ok(), "fault recovery after consecutive good readings");
        f.update(3.25, t += 0.02);
        check(f.health() == PositionalTurretFeedback.Health.OUT_OF_RANGE, "above the table = out of range");
        for (int i = 0; i < 6; i++) f.update(1.72, t += 0.02);
        f.update(2.8, t += 0.001);   // 50 deg in 1 ms
        check(f.health() == PositionalTurretFeedback.Health.JUMP, "impossible jump detected");
        for (int i = 0; i < 6; i++) f.update(2.8, t += 0.02);
        f.noReading(t += 0.5);
        check(f.health() == PositionalTurretFeedback.Health.STALE, "no readings for 0.5 s = stale");
        for (int i = 0; i < 6; i++) f.update(2.8, t += 0.02);
        check(f.ok(), "recovers from stale");
        f.commanded(-30);   // told to go far away; it does not move
        for (int i = 0; i < 80; i++) f.update(2.8, t += 0.02);
        check(f.health() == PositionalTurretFeedback.Health.NOT_FOLLOWING, "commanded but not moving = not following");
        TurretFeedbackCalibration bad = cal();
        bad.points.clear();
        check(new PositionalTurretFeedback(bad, 3.3).health() == PositionalTurretFeedback.Health.UNCALIBRATED, "no calibration = uncalibrated, never ok");
    }

    private static void controller() {
        PositionalTurretController c = new PositionalTurretController(-50, 50);
        PositionalTurretController.Output o = c.update(PositionalTurretController.Mode.HOLD_CENTER, 0, true, 10, 0, 0.02);
        near(o.commandDeg, 0, 1e-9, "hold centre commands 0");
        o = c.update(PositionalTurretController.Mode.MANUAL, 100, true, 0, 0, 0.1);
        near(o.commandDeg, 10, 1e-9, "manual: rate x time, positive = left");
        for (int i = 0; i < 100; i++) o = c.update(PositionalTurretController.Mode.MANUAL, 100, true, Math.max(-50, Math.min(50, c.lastCommandDeg())), 0, 0.1);
        near(c.lastCommandDeg(), 50, 1e-9, "manual never passes the soft limit");
        o = c.update(PositionalTurretController.Mode.MANUAL, -1, true, 10, 0, 0.02);
        near(o.commandDeg, 10 - 0.02, 1e-9, "manual restarts from the measured angle when the command is far from it (no wind-up)");
        c = new PositionalTurretController(-50, 50);
        o = c.update(PositionalTurretController.Mode.AUTO_CAMERA, 5, true, 0, 0, 0.02);
        near(o.commandDeg, 5, 1e-9, "camera: measured + error");
        o = c.update(PositionalTurretController.Mode.AUTO_CAMERA, 0.3, true, 5, 0, 0.02);
        check(Double.isNaN(o.commandDeg), "camera: under the deadband nothing new is sent (no twitching when centred)");
        o = c.update(PositionalTurretController.Mode.AUTO_CAMERA, 4, true, 2, 80, 0.02);
        check(Double.isNaN(o.commandDeg) && o.status.contains("SETTLING"), "camera: no correction while the turret is still moving");
        o = c.update(PositionalTurretController.Mode.AUTO_CAMERA, Double.NaN, true, 5, 0, 0.02);
        check(Double.isNaN(o.commandDeg), "no target: hold, no command from an old measurement");
        o = c.update(PositionalTurretController.Mode.AUTO_ANGLE, 120, true, 0, 0, 0.02);
        near(o.commandDeg, 50, 1e-9, "auto angle clamped to the soft limit");
        check(o.atLimit, "and flagged at limit");
        o = c.update(PositionalTurretController.Mode.AUTO_ANGLE, 0, false, 0, 0, 0.02);
        check(o.fault && Double.isNaN(o.commandDeg), "bad feedback: no new command, fault shown");
        c.emergencyStop();
        o = c.update(PositionalTurretController.Mode.HOLD_CENTER, 0, true, 0, 0, 0.02);
        check(o.disable, "emergency stop disables the servo");
        c.clearStop();
        o = c.update(PositionalTurretController.Mode.HOLD_CENTER, 0, true, 0, 0, 0.02);
        check(!o.disable && o.commandDeg == 0, "released: works again");
    }


    /** AndyMark encoder 1:1 on the turret (~1 V per turn = 360 deg/V), straight = 0.5 V, volts rise to the LEFT. */
    private static EncoderTurretCalibration enc() {
        EncoderTurretCalibration c = new EncoderTurretCalibration();
        c.zeroVolts = 0.5;
        c.degPerVolt = 360;
        c.endVoltsA = 0.5 - 135 / 360.0;
        c.endVoltsB = 0.5 + 135 / 360.0;
        c.minDeg = -130;
        c.maxDeg = 130;
        c.powerSign = -1;   // this servo turns RIGHT on + power
        c.verified = true;
        return c;
    }

    private static void crEncoder() {
        EncoderTurretCalibration c = enc();
        check(c.usable(), "1:1 encoder with straight at half scale is usable: " + c.problems());
        near(c.angleAtVolts(0.75), 90, 1e-9, "encoder: volts -> angle, left");
        near(c.angleAtVolts(0.25), -90, 1e-9, "encoder: volts -> angle, right");
        near(c.voltsAtAngle(c.angleAtVolts(0.61)), 0.61, 1e-12, "encoder: round trip");
        near(c.impliedEncoderRatio(), 1.0, 1e-9, "encoder ratio from the measured scale");
        check(c.minDeg <= -125 && c.maxDeg >= 125, "this travel meets +/-125");
        EncoderTurretCalibration back = EncoderTurretCalibration.fromText(c.toText());
        check(back.usable() && back.verified && back.powerSign == -1 && back.zeroVolts == 0.5, "encoder calibration save / load round trip");
        EncoderTurretCalibration fast = enc();
        fast.degPerVolt = 200;   // encoder turns 1.8x per turret turn
        fast.endVoltsA = 0.5 - 135 / 200.0;
        fast.endVoltsB = 0.5 + 135 / 200.0;
        check(!fast.usable(), "encoder geared too fast (travel crosses its jump) is refused: " + fast.problems());
        EncoderTurretCalibration edge = enc();
        edge.zeroVolts = 0.2;
        edge.endVoltsA = 0.2 - 135 / 360.0;
        edge.endVoltsB = 0.2 + 135 / 360.0;
        check(!edge.usable(), "an end at the encoder's 0 V jump is refused (re-clock it)");
        EncoderTurretCalibration noSign = enc();
        noSign.powerSign = 0;
        check(!noSign.usable(), "unmeasured power direction is refused");
        EncoderTurretCalibration wide = enc();
        wide.maxDeg = 140;
        check(!wide.usable(), "soft limit past the measured end is refused");
        check(!EncoderTurretCalibration.fromText(null).usable() && !EncoderTurretCalibration.fromText("revision=1\nzeroVolts=abc\npowerSign=x").usable(), "missing or broken encoder file: unusable, no exception");
        // Same health checks as the positional feedback.
        PositionalTurretFeedback f = new PositionalTurretFeedback(c, 3.3);
        double t = 0;
        for (int i = 0; i < 6; i++) f.update(0.5, t += 0.02);
        check(f.ok(), "encoder feedback healthy");
        near(f.angleDeg(), 0, 1e-9, "encoder feedback reads straight");
        f.update(0.0, t += 0.02);
        check(f.health() == PositionalTurretFeedback.Health.DISCONNECTED, "encoder unplugged (0 V) = disconnected");
        for (int i = 0; i < 6; i++) f.update(0.5, t += 0.02);
        f.update(0.98, t += 0.02);
        check(!f.ok(), "reading past the measured end (a jump) is rejected");
    }

    private static void crDrive() {
        EncoderTurretCalibration c = enc();
        CrTurretDrive d = new CrTurretDrive();
        CrTurretDrive.Output o = d.update(c, 30, 0, 0, true, 0);
        check(o.power < 0 && Math.abs(o.power) <= c.maxPower, "target to the LEFT: power with the calibrated sign (+ power turns right here)");
        o = d.update(c, -30, 0, 0, true, 0.02);
        check(o.power > 0, "target to the right: the other way");
        o = d.update(c, 0.5, 0, 0, true, 0.04);
        check(o.power == 0 && o.onTarget, "inside tolerance and still: no power (no buzzing)");
        o = d.update(c, 30, 0, 0, false, 0.06);
        check(o.power == 0, "no trusted angle: no power");
        o = d.update(c, Double.NaN, 0, 0, true, 0.08);
        check(o.power == 0, "no target: no power");
        o = d.update(c, 200, 129, 0, true, 0.1);
        check(Math.abs(o.power) < c.maxPower * 0.2, "1 deg from the soft limit: only a crawl toward it");
        o = d.update(c, 200, 131, 0, true, 0.12);
        check(o.power == 0, "past the soft limit: nothing further out");
        o = d.update(c, 0, 131, 0, true, 0.14);
        check(o.power != 0 && o.power * c.powerSign < 0, "past the limit: may still come back toward the middle");
        double small = Math.abs(d.update(c, 3, 0, 0, true, 0.16).power);
        check(small >= c.minPower, "small error still beats friction");
        o = d.update(c, 10, 0, 0, true, 0.18);
        double damped = Math.abs(d.update(c, 10, 0, 100, true, 0.2).power);
        check(damped < Math.abs(o.power), "moving fast toward the target: damping cuts power");
        CrTurretDrive w = new CrTurretDrive();
        double t = 0;
        for (int i = 0; i < 25; i++) o = w.update(c, 60, 0, -50, true, t += 0.02);   // pushing left, moving right fast
        check(o.fault && o.power == 0 && w.faulted(), "pushing one way but turning the other: latched stop");
        check(w.update(c, 60, 0, 0, true, t += 0.02).power == 0, "stays stopped until reset");
        w.reset();
        check(w.update(c, 60, 0, 0, true, t += 0.02).power != 0, "reset: drives again");
    }

    private static void solver() {
        TurretAimSolver.Config sc = new TurretAimSolver.Config();
        sc.minDeg = -60;
        sc.maxDeg = 60;
        TurretAimSolver s = new TurretAimSolver(sc);
        TurretAimSolver.Output o = s.solve(30, 0, true, false, 0.02);
        near(o.commandDeg, 30, 1e-9, "reachable target is commanded directly");
        check(!o.assisting && o.chassisDegPerSec == 0, "no chassis assist in the middle");
        o = s.solve(30 + 360, 0, true, false, 0.02);
        near(o.commandDeg, 30, 1e-9, "equivalent angle (+360) is brought into range");
        o = s.solve(170, 0, true, false, 0.02);
        check(o.outOfReach && o.commandDeg == 60, "behind the robot: wait at the nearer limit, never through the rear");
        check(o.assisting && o.chassisDegPerSec > 0, "and ask the chassis to turn left");
        double prev = o.chassisDegPerSec;
        o = s.solve(170, 60, true, false, 0.02);
        check(o.chassisDegPerSec > prev && o.chassisDegPerSec - prev <= sc.assistRampDegPerSec2 * 0.02 + 1e-9, "assist ramps up gently");
        o = s.solve(-170, 0, true, false, 0.02);
        check(o.commandDeg == -60 && o.chassisDegPerSec <= 0, "other side: right limit, request drops at once (no reversing push)");
        TurretAimSolver h = new TurretAimSolver(sc);
        h.solve(55, 50, true, false, 0.02);
        check(h.solve(55, 50, true, false, 0.02).assisting, "past 80% of the limit: assisting");
        check(h.solve(40, 40, true, false, 0.02).assisting, "hysteresis: still assisting between exit and enter");
        check(!h.solve(30, 30, true, false, 0.02).assisting, "inside the exit band: stops");
        check(!h.solve(55, 50, false, false, 0.02).assisting, "no assist with bad localization");
        check(h.solve(55, 50, true, true, 0.02).chassisDegPerSec == 0, "no assist while the driver turns");
        near(TurretAimSolver.bearingDeg(0, 0, 90, 0, 10), 0, 1e-9, "bearing: straight ahead");
        near(TurretAimSolver.bearingDeg(0, 0, 0, 0, 10), 90, 1e-9, "bearing: to the left");
        near(TurretAimSolver.bearingDeg(0, 0, 0, -10, -0.0001), -180, 0.01, "bearing wraps to +-180");
    }

    private static List<TagObservation> frame(double t, Object... tags) {
        List<TagObservation> l = new ArrayList<TagObservation>();
        for (int i = 0; i < tags.length; i += 3) {
            int id = (Integer) tags[i];
            double tx = (Double) tags[i + 1], height = (Double) tags[i + 2];
            // Camera level (pitch 0): height above camera = -y.
            l.add(new TagObservation(id, tx, 0, 0, -height, 60, t));
        }
        return l;
    }

    private static void selector() {
        check(HiveTagMap.cellOf(30) == HiveTagMap.Cell.RED_FAR && HiveTagMap.cellOf(37) == HiveTagMap.Cell.RED_AUDIENCE
                && HiveTagMap.cellOf(38) == HiveTagMap.Cell.BLUE_AUDIENCE && HiveTagMap.cellOf(45) == HiveTagMap.Cell.BLUE_FAR, "tag IDs match manual 9.9");
        check(HiveTagMap.cellOf(29) == null && HiveTagMap.cellOf(46) == null, "other IDs are not targets");
        check(HiveTagMap.ours(31, AllianceColor.RED) && !HiveTagMap.ours(40, AllianceColor.RED), "alliance filter");

        HiveTargetSelector.Config vc = new HiveTargetSelector.Config();
        vc.cameraSign = 1;
        vc.cameraPitchDeg = 0;
        HiveTargetSelector s = new HiveTargetSelector(vc);
        double t = 0;
        HiveTargetSelector.Result r = s.update(frame(t, 40, 0.0, 30.0), t, AllianceColor.RED);
        check(r.state == HiveTargetSelector.State.NO_TARGET, "red robot ignores blue tags");
        r = s.update(frame(t += 0.02, 31, -4.0, 30.0), t, AllianceColor.RED);
        check(r.state == HiveTargetSelector.State.ACQUIRING && Double.isNaN(r.errorDeg), "first frame: acquiring, no error output yet");
        s.update(frame(t += 0.02, 31, -4.0, 30.0), t, AllianceColor.RED);
        r = s.update(frame(t += 0.02, 31, -4.0, 30.0), t, AllianceColor.RED);
        check(r.state == HiveTargetSelector.State.LOCKED && r.cell == HiveTagMap.Cell.RED_FAR, "three frames: locked");
        near(r.errorDeg, 4, 1e-9, "sign: tag LEFT of centre (tx -4) = +4 deg left");
        r = s.update(frame(t += 0.02, 31, -6.0, 30.0, 35, 0.5, 30.0), t, AllianceColor.RED);
        check(r.cell == HiveTagMap.Cell.RED_FAR, "a more central other CELL does not steal the lock");
        r = s.update(frame(t += 0.02), t, AllianceColor.RED);
        check(r.state == HiveTargetSelector.State.COASTING && Double.isNaN(r.errorDeg), "lost briefly: coasting, no stale error drives the turret");
        r = s.update(frame(t += 0.3, 31, -2.0, 30.0), t, AllianceColor.RED);
        check(r.state == HiveTargetSelector.State.LOCKED && r.cell == HiveTagMap.Cell.RED_FAR, "reacquired the same CELL");
        r = s.update(frame(t += 1.0), t, AllianceColor.RED);
        check(r.state == HiveTargetSelector.State.NO_TARGET, "lost too long: lock released");
        r = s.update(frame(t += 0.02, 31, -2.0, 30.0), t + 0.5, AllianceColor.RED);
        check(r.state == HiveTargetSelector.State.NO_TARGET, "stale frame (0.5 s old) is rejected");
        vc.cameraSign = -1;
        HiveTargetSelector inv = new HiveTargetSelector(vc);
        for (int i = 0; i < 3; i++) r = inv.update(frame(t += 0.02, 31, -4.0, 30.0), t, AllianceColor.RED);
        near(r.errorDeg, -4, 1e-9, "upside-down camera flips the sign");

        // Tipped detection: both red CELLs seen; RED_FAR higher = up. Then the partner tips it.
        vc.cameraSign = 1;
        HiveTargetSelector tip = new HiveTargetSelector(vc);
        for (int i = 0; i < 3; i++) r = tip.update(frame(t += 0.02, 35, 1.0, 20.0), t, AllianceColor.RED);
        check(r.cell == HiveTagMap.Cell.RED_AUDIENCE && r.shootable, "no up/down belief yet: locked CELL is shootable");
        for (int i = 0; i < 3; i++) r = tip.update(frame(t += 0.02, 35, 1.0, 20.0, 31, -8.0, 40.0), t, AllianceColor.RED);
        check(tip.upCell() == null, "a few frames are not enough to decide which CELL is up");
        for (int i = 0; i < 30; i++) r = tip.update(frame(t += 0.02, 35, 1.0, 20.0, 31, -8.0, 40.0), t, AllianceColor.RED);
        check(tip.upCell() == HiveTagMap.Cell.RED_FAR, "many agreeing frames: the higher CELL is up");
        check(r.cell == HiveTagMap.Cell.RED_FAR, "lock moved to the upward CELL");
        r = tip.update(frame(t += 0.02, 35, 1.0, 20.0, 31, -8.0, 40.0, 33, 0.0, 10.0), t, AllianceColor.RED);
        tip.update(frame(t += 0.02, 35, 1.0, 45.0, 31, -8.0, 15.0), t, AllianceColor.RED);
        check(tip.upCell() == HiveTagMap.Cell.RED_FAR, "one contradicting frame does not flip the belief");
        for (int i = 0; i < 30; i++) r = tip.update(frame(t += 0.02, 35, 1.0, 45.0, 31, -8.0, 15.0), t, AllianceColor.RED);
        check(tip.upCell() == HiveTagMap.Cell.RED_AUDIENCE && r.cell == HiveTagMap.Cell.RED_AUDIENCE, "partner tipped it: switches to the other CELL");
        for (int i = 0; i < 3; i++) r = tip.update(frame(t += 0.02, 31, -8.0, 15.0), t, AllianceColor.RED);
        check(r.state != HiveTargetSelector.State.LOCKED || r.cell != HiveTagMap.Cell.RED_FAR, "the downward CELL is never locked");
        vc.cameraPitchDeg = Double.NaN;
        HiveTargetSelector noPitch = new HiveTargetSelector(vc);
        for (int i = 0; i < 40; i++) noPitch.update(frame(t += 0.02, 35, 1.0, 20.0, 31, -8.0, 40.0), t, AllianceColor.RED);
        check(noPitch.upCell() == null, "no measured pitch: no up/down belief (no guessing)");
    }

    private static void fieldModel() {
        HiveFieldModel m = new HiveFieldModel();
        HiveTagMap.Cell c = HiveTagMap.Cell.RED_FAR;
        check(Double.isNaN(m.bearingDeg(c, 0, 0, 0)), "unknown CELL: no bearing");
        // Target at (100, 50). Robot at origin facing +x, turret 10 deg left, camera sees it at the right angle.
        double trueBearing = Math.toDegrees(Math.atan2(50, 100));
        for (int i = 0; i < 6; i++) m.observe(c, 0, 0, 0, 10, trueBearing - 10, Math.hypot(100, 50));
        check(m.known(c), "learned after enough sightings");
        near(m.bearingDeg(c, 0, 0, 0), trueBearing, 1e-6, "bearing from where it was seen");
        near(m.bearingDeg(c, 100, 0, 90), 0, 1e-6, "bearing from another pose (target straight ahead)");
        m.observe(c, 0, 0, 0, 10, trueBearing + 30, 112);
        near(m.bearingDeg(c, 0, 0, 0), trueBearing, 1e-6, "an outlier sighting is ignored");
    }

    private static CompressionController.Calibration comp() {
        CompressionController.Calibration c = new CompressionController.Calibration();
        c.pollenPosition = 0.27;
        c.nectarPosition = 0.67;
        c.safeMin = 0.25;
        c.safeMax = 0.70;
        c.fullMoveSec = 0.4;
        c.extraSec = 0.05;
        return c;
    }

    private static void compression() {
        CompressionController cc = new CompressionController(comp());
        double t = 10;
        near(cc.select(BallType.POLLEN, CompressionController.Step.LOAD, t), 0.67, 1e-9, "pollen loads at the nectar (open) gap");
        check(!cc.ready(t), "not ready right after the first command");
        check(cc.ready(t + 0.5), "ready after a full move's time");
        near(cc.select(BallType.POLLEN, CompressionController.Step.SHOOT, t + 1), 0.27, 1e-9, "pollen shoots squeezed");
        check(!cc.ready(t + 1.2) && cc.ready(t + 1.46), "settling time scales with the move (0.05 + 0.4)");
        near(cc.select(BallType.NECTAR, CompressionController.Step.SHOOT, t + 2), 0.67, 1e-9, "nectar always at the nectar gap");
        check(cc.describe(t + 2).contains("ESTIMATED"), "readiness is reported as estimated");
        CompressionController.Calibration unsafe = comp();
        unsafe.pollenPosition = 0.1;
        check(!unsafe.usable(), "a setting outside the safe range is refused");
        CompressionController none = new CompressionController(CompressionController.Calibration.fromText(null));
        check(!none.calibrated() && Double.isNaN(none.select(BallType.POLLEN, CompressionController.Step.SHOOT, 0)), "uncalibrated: nothing is sent");
        CompressionController.Calibration back = CompressionController.Calibration.fromText(comp().toText());
        check(back.usable() && back.pollenPosition == 0.27, "save / load round trip");
    }

    private static void shooter() {
        ShooterStateMachine.Config c = new ShooterStateMachine.Config();
        ShooterStateMachine s = new ShooterStateMachine(c);
        double t = 0;
        ShooterStateMachine.Output o = s.update(false, false, 0, 3000, true, true, t);
        check(o.state == ShooterStateMachine.State.OFF && !o.flywheelOn && o.transfer == 0, "off");
        o = s.update(true, false, 0, 3000, true, true, t += 0.02);
        check(o.state == ShooterStateMachine.State.SPINNING_UP && o.transfer == -1, "preload: transfer backs off as spin-up starts");
        o = s.update(true, true, 1000, 3000, true, true, t += 0.2);
        check(o.transfer == 0 && o.holdTransfer, "fire held during spin-up: no feeding");
        o = s.update(true, true, 2950, 3000, true, true, t += 0.02);
        check(o.state == ShooterStateMachine.State.AT_SPEED && o.transfer == 0, "at speed but not settled: no feeding");
        o = s.update(true, true, 2960, 3000, false, true, t += 0.3);
        check(o.state == ShooterStateMachine.State.AT_SPEED, "compression not ready: not READY");
        o = s.update(true, false, 2960, 3000, true, true, t += 0.02);
        check(o.state == ShooterStateMachine.State.READY && o.justBecameReady, "settled + compression: READY");
        o = s.update(true, true, 2960, 3000, true, true, t += 0.02);
        check(o.state == ShooterStateMachine.State.FEEDING && o.transfer == 1, "fire: feeding");
        o = s.update(true, true, 2700, 3000, true, true, t += 0.05);
        check(o.shotSeen && o.state == ShooterStateMachine.State.RECOVERING && o.transfer == 0, "rpm drop = shot seen, feeding stops");
        check(s.shots() == 1, "shot counted");
        o = s.update(true, true, 2800, 3000, true, true, t += 0.1);
        check(o.transfer == 0, "no feeding into a slow wheel");
        s.update(true, true, 2990, 3000, true, true, t += 0.02);
        o = s.update(true, true, 2990, 3000, true, true, t += 0.2);
        check(o.state == ShooterStateMachine.State.READY, "recovered: ready for the next shot");
        o = s.update(true, true, 2990, 3000, true, true, t += 0.02);
        for (int i = 0; i < 80; i++) o = s.update(true, true, 2990, 3000, true, true, t += 0.02);
        check(o.state == ShooterStateMachine.State.FAULT && o.transfer == 0 && o.fault.contains("no shot"), "feeding with no rpm drop: fault, feeding stops");
        o = s.update(true, true, 2990, 3000, true, true, t += 0.02);
        check(o.state == ShooterStateMachine.State.FAULT, "fault holds while fire is held (no endless retry)");
        o = s.update(true, false, 2990, 3000, true, true, t += 0.02);
        check(o.state == ShooterStateMachine.State.SPINNING_UP, "fault clears when fire is released");
        ShooterStateMachine slow = new ShooterStateMachine(c);
        for (int i = 0; i < 300; i++) o = slow.update(true, true, 1500, 3000, true, false, i * 0.02);
        check(o.state == ShooterStateMachine.State.FAULT && o.fault.contains("never reached"), "spin-up timeout = fault, never fed");
        ShooterStateMachine noEnc = new ShooterStateMachine(c);
        for (int i = 0; i < 50; i++) o = noEnc.update(true, true, Double.NaN, 3000, true, false, i * 0.02);
        check(o.transfer != 1, "no encoder reading: never feeds");
        o = noEnc.update(false, true, Double.NaN, 3000, true, false, 2);
        check(o.state == ShooterStateMachine.State.OFF && !o.flywheelOn, "disable stops everything");
    }

    private static void jams() {
        JamMonitor.Config c = new JamMonitor.Config();
        c.stallAmps = 5;
        JamMonitor j = new JamMonitor(c);
        double t = 0;
        near(j.update(1, 2, false, false, t), 1, 0, "normal current: runs");
        for (int i = 0; i < 10; i++) j.update(1, 7, false, false, t += 0.05);
        check(j.state() == JamMonitor.State.REVERSING, "stall current for > 0.3 s: reverse");
        near(j.update(1, 7, false, false, t += 0.05), -1, 0, "reversing");
        for (int i = 0; i < 6; i++) j.update(1, 2, false, false, t += 0.05);
        check(j.state() == JamMonitor.State.OK, "retry after the reverse");
        for (int r = 0; r < 3; r++) for (int i = 0; i < 20; i++) j.update(1, 7, false, false, t += 0.05);
        check(j.state() == JamMonitor.State.FAULT, "after max retries: fault (bounded)");
        near(j.update(1, 7, false, false, t += 0.05), 0, 0, "fault: transfer off");
        j.update(0, 0, false, false, t += 0.05);
        check(j.state() == JamMonitor.State.OK, "releasing the button resets it");
        JamMonitor s = new JamMonitor(new JamMonitor.Config());
        for (int i = 0; i < 30; i++) s.update(1, Double.NaN, true, true, t += 0.05);
        check(s.describe().contains("sensor"), "ball stuck at the sensor while feeding is detected and located: " + s.describe());
        JamMonitor noAmps = new JamMonitor(new JamMonitor.Config());
        for (int i = 0; i < 30; i++) noAmps.update(1, 9, false, false, t += 0.05);
        check(noAmps.state() == JamMonitor.State.OK, "no measured threshold: current check off");
        // unused helpers keep imports honest
        check(Collections.emptyList().isEmpty() && Arrays.asList(1).size() == 1, "sanity");
    }
}
