package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.match.AllianceColor;
import org.firstinspires.ftc.teamcode.vision.hive.CameraGeometry;
import org.firstinspires.ftc.teamcode.vision.hive.FrameDeduper;
import org.firstinspires.ftc.teamcode.vision.hive.HiveCalibration;
import org.firstinspires.ftc.teamcode.vision.hive.HiveState;
import org.firstinspires.ftc.teamcode.vision.hive.HiveTagMap;
import org.firstinspires.ftc.teamcode.vision.hive.HiveTargeting;
import org.firstinspires.ftc.teamcode.vision.hive.PoseHistory;
import org.firstinspires.ftc.teamcode.vision.hive.TagObservation;

import java.util.ArrayList;
import java.util.List;

/**
 * Phase 2 HIVE targeting on a SYNTHETIC field: tag clusters placed in 3D, projected through an upside-down camera on
 * a turret on a moving robot. Shape only; real tilts, offsets and geometry come from Setup 6.
 */
public final class Phase2VisionScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    private static void near(double a, double b, double tol, String what) { check(Math.abs(a - b) <= tol, what + " (" + a + " vs " + b + ")"); }

    public static void main(String[] args) {
        geometry();
        targeting();
        System.out.println("PHASE 2 VISION CHECKS PASSED (" + passed + ")");
    }

    static CameraGeometry geo() {
        CameraGeometry g = new CameraGeometry();
        g.upsideDown = true; g.pitchDeg = 15; g.yawDeg = 1.5; g.camForwardIn = 3; g.camLeftIn = -1; g.camUpIn = 9;
        g.pivotForwardIn = -2; g.pivotLeftIn = 0.5; g.orientationVerified = true;
        return g;
    }

    /** Inverse of cameraToTurret, for the simulation. */
    static double[] turretToCamera(CameraGeometry g, double[] t) {
        double f2 = t[0] - g.camForwardIn, l2 = t[1] - g.camLeftIn, u1 = t[2] - g.camUpIn;
        double w = Math.toRadians(g.yawDeg), p = Math.toRadians(g.pitchDeg);
        double f1 = f2 * Math.cos(w) + l2 * Math.sin(w), l = -f2 * Math.sin(w) + l2 * Math.cos(w);
        double f = f1 * Math.cos(p) + u1 * Math.sin(p), u = -f1 * Math.sin(p) + u1 * Math.cos(p);
        double x = -l, y = -u, z = f;
        if (g.upsideDown) { x = -x; y = -y; }
        return new double[]{x, y, z};
    }

    static double[] robotToTurret(CameraGeometry g, double[] r, double turretDeg) {
        double a = Math.toRadians(-turretDeg), dx = r[0] - g.pivotForwardIn, dy = r[1] - g.pivotLeftIn;
        return new double[]{dx * Math.cos(a) - dy * Math.sin(a), dx * Math.sin(a) + dy * Math.cos(a), r[2]};
    }

    static void geometry() {
        CameraGeometry g = geo();
        double[] t = {50, 12, 30};
        double[] cam = turretToCamera(g, t);
        double[] back = g.cameraToTurret(cam[0], cam[1], cam[2]);
        for (int k = 0; k < 3; k++) near(back[k], t[k], 1e-9, "Geometry: camera<->turret round trip " + k);
        // Upside down: a target up and to the LEFT appears with x>0 (camera's right) and y>0 (camera's down) in camera space.
        CameraGeometry flat = new CameraGeometry(); flat.upsideDown = true; flat.pitchDeg = 0; flat.camUpIn = 0;
        double[] c = turretToCamera(flat, new double[]{50, 10, 10});
        check(c[0] > 0 && c[1] > 0, "Geometry: upside-down flips BOTH x and y");
        flat.upsideDown = false;
        c = turretToCamera(flat, new double[]{50, 10, 10});
        check(c[0] < 0 && c[1] < 0, "Geometry: right-side-up: left = -x, up = -y");
        double[] r = g.turretToRobot(new double[]{10, 0, 0}, 90);
        near(r[0], g.pivotForwardIn, 1e-9, "Geometry: turret 90 deg left, x"); near(r[1], 10 + g.pivotLeftIn, 1e-9, "Geometry: turret 90 deg left, y");
        double[] f = CameraGeometry.robotToField(new double[]{10, 0, 0}, 5, 5, 90);
        near(f[0], 5, 1e-9, "Geometry: robot->field x"); near(f[1], 15, 1e-9, "Geometry: robot->field y");
        double[] rr = CameraGeometry.fieldToRobot(f, 5, 5, 90);
        near(rr[0], 10, 1e-9, "Geometry: field->robot round trip");
        near(g.txToLeftDeg(-5), -5 + 1.5, 1e-9, "Geometry: tx sign upside down");
        FrameDeduper d = new FrameDeduper();
        List<TagObservation> fr = new ArrayList<TagObservation>();
        fr.add(new TagObservation(30, 1, 2, 0, 0, 50, 1.0));
        check(d.isNew(fr, 1.000), "Dedupe: first read is new");
        check(!d.isNew(fr, 1.002), "Dedupe: same image read again is not new");
        check(d.isNew(fr, 1.040), "Dedupe: next image is new");
    }

    // ---------------------------------------------------------------- synthetic HIVE
    /** RED HIVE: FAR cluster centre (110, 10, 30), AUDIENCE cluster (110, -20, 30); cluster tilt depends on state. */
    static final double UP_TILT = -55, DOWN_TILT = -5;

    static double[][] cluster(HiveTagMap.Cell cell, double tiltDeg) {
        double[] c = HiveState.isFar(cell) ? new double[]{110, 10, HiveState.isFar(cell) ? 30 : 30} : new double[]{110, -20, 30};
        double e = Math.toRadians(tiltDeg);
        double[] n = {-Math.cos(e), 0, Math.sin(e)}, h = {0, 1, 0};
        double[] v = {n[1] * h[2] - n[2] * h[1], n[2] * h[0] - n[0] * h[2], n[0] * h[1] - n[1] * h[0]};
        double[][] out = new double[4][];
        double[][] grid = {{-2.5, -2.5}, {2.5, -2.5}, {-2.5, 2.5}, {2.5, 2.5}};
        for (int i = 0; i < 4; i++) out[i] = new double[]{c[0] + grid[i][0] * h[0] + grid[i][1] * v[0], c[1] + grid[i][0] * h[1] + grid[i][1] * v[1], c[2] + grid[i][0] * h[2] + grid[i][1] * v[2]};
        return out;
    }

    static double t;

    /** Camera frame for a robot at (x,y,heading) and turret angle; tags of the given cells, tiltFar/tiltAud. */
    static List<TagObservation> frame(CameraGeometry g, double rx, double ry, double hdg, double turret, double tiltFar, double tiltAud, boolean[] visible, double capture) {
        List<TagObservation> f = new ArrayList<TagObservation>();
        HiveTagMap.Cell[] cells = {HiveTagMap.Cell.RED_FAR, HiveTagMap.Cell.RED_AUDIENCE};
        for (int k = 0; k < 2; k++) {
            if (Double.isNaN(k == 0 ? tiltFar : tiltAud)) continue;
            double[][] tags = cluster(cells[k], k == 0 ? tiltFar : tiltAud);
            for (int i = 0; i < 4; i++) {
                if (visible != null && !visible[i]) continue;
                double[] r = CameraGeometry.fieldToRobot(tags[i], rx, ry, hdg);
                double[] cam = turretToCamera(g, robotToTurret(g, r, turret));
                f.add(new TagObservation(cells[k].firstId + i, Math.toDegrees(Math.atan2(cam[0], cam[2])), 0, cam[0], cam[1], cam[2], capture));
            }
        }
        // A BLUE tag in view must be ignored.
        double[] r = CameraGeometry.fieldToRobot(new double[]{110, 40, 30}, rx, ry, hdg);
        double[] cam = turretToCamera(g, robotToTurret(g, r, turret));
        f.add(new TagObservation(42, 0, 0, cam[0], cam[1], cam[2], capture));
        return f;
    }

    static HiveCalibration cal(boolean taught) {
        HiveCalibration c = new HiveCalibration();
        CameraGeometry g = geo();
        c.camera.upsideDown = g.upsideDown; c.camera.pitchDeg = g.pitchDeg; c.camera.yawDeg = g.yawDeg; c.camera.camForwardIn = g.camForwardIn;
        c.camera.camLeftIn = g.camLeftIn; c.camera.camUpIn = g.camUpIn; c.camera.pivotForwardIn = g.pivotForwardIn; c.camera.pivotLeftIn = g.pivotLeftIn;
        c.camera.orientationVerified = true;
        if (taught) {
            for (HiveTagMap.Cell cell : new HiveTagMap.Cell[]{HiveTagMap.Cell.RED_FAR, HiveTagMap.Cell.RED_AUDIENCE}) { c.tiltUpDeg[cell.ordinal()] = UP_TILT; c.tiltDownDeg[cell.ordinal()] = DOWN_TILT; }
            // Opening 6 in to the robot's left of the observed cluster centre, both states, both clusters (shape only).
            for (int i = 0; i < 4; i++) for (int k = 0; k < 2; k++) { c.lateralIn[i][k] = 0; c.depthIn[i][k] = 0; }
        }
        return c;
    }

    static double[] robot(double x, double y, double h, double turret) { return new double[]{x, y, h, turret}; }

    static void targeting() {
        CameraGeometry g = geo();
        HiveTargeting ht = new HiveTargeting(new HiveTargeting.Config(), cal(true));
        PoseHistory hist = new PoseHistory(100);
        t = 0;
        HiveTargeting.Result r = null;
        // FAR is up (FAR cluster tilted "up", AUDIENCE cluster "down"). Same image read 10 times = 1 frame: no state yet.
        List<TagObservation> one = frame(g, 0, 0, 0, 0, UP_TILT, DOWN_TILT, null, 0.0);
        for (int i = 0; i < 10; i++) { t += 0.002; hist.add(t, 0, 0, 0, 0); r = ht.update(one, 0.0, t, hist, robot(0, 0, 0, 0), true, AllianceColor.RED); }
        check(r.state == HiveState.UNKNOWN, "Targeting: one image read 10 times is ONE observation (no state change)");
        for (int i = 0; i < 8; i++) { t += 0.05; hist.add(t, 0, 0, 0, 0); r = ht.update(frame(g, 0, 0, 0, 0, UP_TILT, DOWN_TILT, null, t - 0.03), t - 0.03, t, hist, robot(0, 0, 0, 0), true, AllianceColor.RED); }
        check(r.state == HiveState.FAR_UP && r.stateFresh, "Targeting: FAR_UP from cluster tilt");
        check(r.upCell == HiveTagMap.Cell.RED_FAR, "Targeting: up cell is ours (BLUE tag ignored)");
        check(r.shootable, "Targeting: shootable once state + aim point known: " + r.notShootableWhy);
        double want = Math.toDegrees(Math.atan2(10 - 0.5, 110 - (-2)));   // FAR cluster centre from the pivot
        check(r.observedCell == HiveTagMap.Cell.RED_FAR || r.observedCell == HiveTagMap.Cell.RED_AUDIENCE, "Targeting: observed one of our clusters");
        double expect = r.observedCell == HiveTagMap.Cell.RED_FAR ? want : Math.toDegrees(Math.atan2(-20 - 0.5, 112));
        near(r.turretAngleDeg, expect, 0.3, "Targeting: turret angle to the cluster centre (full 3D upside-down transform)");

        // Same cluster, only 1 tag visible: centre does not jump (learned in-plane offsets).
        double full = r.turretAngleDeg, fullDist = r.horizontalIn;
        for (int i = 0; i < 3; i++) { t += 0.05; hist.add(t, 0, 0, 0, 0); r = ht.update(frame(g, 0, 0, 0, 0, r.observedCell == HiveTagMap.Cell.RED_FAR ? UP_TILT : Double.NaN, r.observedCell == HiveTagMap.Cell.RED_FAR ? Double.NaN : DOWN_TILT, new boolean[]{false, false, false, true}, t - 0.03), t - 0.03, t, hist, robot(0, 0, 0, 0), true, AllianceColor.RED); }
        near(r.turretAngleDeg, full, 0.2, "Targeting: one tag left -> same aim (no jump)");
        near(r.horizontalIn, fullDist, 0.5, "Targeting: one tag left -> same distance");

        // Latency: image exposed 80 ms ago at turret 0; turret has since turned to 20 deg. Output must still be the same field direction.
        HiveTargeting lt = new HiveTargeting(new HiveTargeting.Config(), cal(true));
        PoseHistory lh = new PoseHistory(100);
        double tt = 10;
        for (int i = 0; i < 6; i++) { tt += 0.05; lh.add(tt, 0, 0, 0, 0); lt.update(frame(g, 0, 0, 0, 0, UP_TILT, DOWN_TILT, null, tt - 0.01), tt - 0.01, tt, lh, robot(0, 0, 0, 0), true, AllianceColor.RED); }
        double cap = tt + 0.01;
        lh.add(cap, 0, 0, 0, 0);
        tt = cap + 0.08;
        lh.add(tt, 0, 0, 0, 20);
        HiveTargeting.Result lr = lt.update(frame(g, 0, 0, 0, 0, UP_TILT, DOWN_TILT, null, cap), cap, tt, lh, robot(0, 0, 0, 20), true, AllianceColor.RED);
        HiveTargeting.Result truth = new HiveTargeting(new HiveTargeting.Config(), cal(true)).update(frame(g, 0, 0, 0, 0, UP_TILT, DOWN_TILT, null, tt), tt, tt, still(tt, 0), robot(0, 0, 0, 0), true, AllianceColor.RED);
        near(lr.turretAngleDeg, truth.turretAngleDeg, 0.3, "Targeting: latency-corrected with the turret angle at capture");
        // Without history the frame cannot be compensated: Phase 3 (R06) drops it instead of aiming 20 deg off.
        HiveTargeting naive = new HiveTargeting(new HiveTargeting.Config(), cal(true));
        HiveTargeting.Result nr = naive.update(frame(g, 0, 0, 0, 0, UP_TILT, DOWN_TILT, null, cap), cap, tt, null, robot(0, 0, 0, 20), true, AllianceColor.RED);
        check(nr.uncompensatedFrames == 1 && !Double.isFinite(nr.turretAngleDeg) && !nr.shootable, "Targeting: no pose history -> frame flagged uncompensated, never used");

        // Memory: tag out of view, robot drives and turns; aim still right; then expires; search angle remains.
        double[] pos = {20, 5, 30};
        hist.add(t + 1.0, pos[0], pos[1], pos[2], 0);
        r = ht.update(new ArrayList<TagObservation>(), t, t + 1.0, hist, robot(pos[0], pos[1], pos[2], 0), true, AllianceColor.RED);
        check(r.source == HiveTargeting.Source.MEMORY, "Targeting: out of view -> memory");
        double aimNow = Math.toDegrees(Math.atan2((r.observedCell == HiveTagMap.Cell.RED_FAR ? 10 : -20) - (5 + Math.sin(Math.toRadians(30)) * -2 + 0.5 * Math.cos(Math.toRadians(30))),
                110 - (20 + Math.cos(Math.toRadians(30)) * -2 - 0.5 * Math.sin(Math.toRadians(30))))) - 30;
        near(r.turretAngleDeg, aimNow, 1.0, "Targeting: memory aim follows the robot's motion");
        check(!r.shootable && r.notShootableWhy.contains("ago"), "Targeting: memory older than the shot limit does not allow a shot");
        r = ht.update(new ArrayList<TagObservation>(), t, t + 20, hist, robot(pos[0], pos[1], pos[2], 0), true, AllianceColor.RED);
        check(r.source == HiveTargeting.Source.NONE && Double.isFinite(r.searchTurretDeg), "Targeting: memory expired -> turret told where to look, not stuck");

        // Tipping: clusters go between the taught tilts -> TIPPING (pause), then AUDIENCE_UP after votes.
        double tb = t + 30;
        for (int i = 0; i < 3; i++) { tb += 0.05; hist.add(tb, 0, 0, 0, 0); r = ht.update(frame(g, 0, 0, 0, 0, -30, -30, null, tb - 0.02), tb - 0.02, tb, hist, robot(0, 0, 0, 0), true, AllianceColor.RED); }
        check(r.state == HiveState.TIPPING && !r.shootable, "Targeting: HIVE tipping detected and shooting paused");
        for (int i = 0; i < 8; i++) { tb += 0.05; hist.add(tb, 0, 0, 0, 0); r = ht.update(frame(g, 0, 0, 0, 0, DOWN_TILT, UP_TILT, null, tb - 0.02), tb - 0.02, tb, hist, robot(0, 0, 0, 0), true, AllianceColor.RED); }
        check(r.state == HiveState.AUDIENCE_UP && r.upCell == HiveTagMap.Cell.RED_AUDIENCE, "Targeting: partner tipped it -> new up cell");

        // Unknown orientation: nothing taught -> no automatic shot.
        HiveTargeting u = new HiveTargeting(new HiveTargeting.Config(), cal(false));
        double tu = 100;
        for (int i = 0; i < 8; i++) { tu += 0.05; r = u.update(frame(g, 0, 0, 0, 0, UP_TILT, Double.NaN, null, tu - 0.02), tu - 0.02, tu, still(tu - 0.02, 0), robot(0, 0, 0, 0), true, AllianceColor.RED); }
        check(r.state == HiveState.UNKNOWN && !r.shootable && Double.isFinite(r.turretAngleDeg), "Targeting: unknown orientation still aims, but never auto-shoots");
        // Wrong alliance: BLUE alliance sees only the one blue tag here.
        HiveTargeting b = new HiveTargeting(new HiveTargeting.Config(), cal(true));
        r = b.update(frame(g, 0, 0, 0, 0, UP_TILT, DOWN_TILT, null, 200), 200, 200.01, still(200, 0), robot(0, 0, 0, 0), true, AllianceColor.BLUE);
        check(r.observedCell == HiveTagMap.Cell.BLUE_FAR, "Targeting: other alliance's tags never chosen");
        HiveCalibration rt = HiveCalibration.fromText(cal(true).toText());
        check(rt.tiltTaught(HiveTagMap.Cell.RED_FAR) && rt.aimOffset(HiveTagMap.Cell.RED_FAR, HiveState.FAR_UP) != null && rt.camera.upsideDown, "Vision calibration: save/load round trip");
        check(!rt.tiltTaught(HiveTagMap.Cell.BLUE_FAR), "Vision calibration: BLUE does NOT borrow RED teaching until the mirror is validated (R11)");
        rt.mirrorValidated = true;
        check(rt.tiltTaught(HiveTagMap.Cell.BLUE_FAR), "Vision calibration: BLUE borrows the mirrored RED teaching once validated");
    }

    /** A pose history holding the robot still (pose 0,0,0, given turret angle) around time t. */
    static PoseHistory still(double t, double turretDeg) {
        PoseHistory h = new PoseHistory(10);
        h.add(t - 0.5, 0, 0, 0, turretDeg);
        h.add(t + 0.5, 0, 0, 0, turretDeg);
        return h;
    }

}
