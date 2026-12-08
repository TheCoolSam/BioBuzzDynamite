package org.firstinspires.ftc.teamcode.test;

import org.firstinspires.ftc.teamcode.match.AllianceColor;
import org.firstinspires.ftc.teamcode.vision.hive.CameraGeometry;
import org.firstinspires.ftc.teamcode.vision.hive.FrameDeduper;
import org.firstinspires.ftc.teamcode.vision.hive.HiveTargeting;
import org.firstinspires.ftc.teamcode.vision.hive.HiveWorldModel;
import org.firstinspires.ftc.teamcode.vision.hive.PoseHistory;
import org.firstinspires.ftc.teamcode.vision.hive.TagObservation;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/** Phase 3 R05/R06: HIVE world model and targeting robustness, on the Phase 2 synthetic field. */
public final class Phase3VisionScenarios {
    private static int passed;

    private static void check(boolean ok, String what) { if (!ok) throw new AssertionError("FAILED: " + what); passed++; }

    private static void near(double a, double b, double tol, String what) { check(Math.abs(a - b) <= tol, what + " (" + a + " vs " + b + ")"); }

    public static void main(String[] args) {
        worldModel();
        deduper();
        targeting();
        normals();
        System.out.println("PHASE 3 VISION CHECKS PASSED (" + passed + ")");
    }

    static void worldModel() {
        HiveWorldModel w = new HiveWorldModel(new HiveWorldModel.Config());
        check(!w.known() && Double.isNaN(w.bearingDeg(0, 0, 0, 0, 0)), "World: unknown at start, no bearing");
        Random rnd = new Random(7);
        for (int i = 0; i < 40; i++) w.observe(100 + rnd.nextGaussian() * 3, 20 + rnd.nextGaussian() * 3, 30, 100, i * 0.1);
        double[] p = w.position();
        check(p != null, "World: known after sightings");
        near(p[0], 100, 1.5, "World: x converges");
        near(p[1], 20, 1.5, "World: y converges");
        double s0 = w.sigmaIn(4.0);
        check(s0 < 3, "World: uncertainty shrinks with sightings (" + s0 + ")");
        check(!w.observe(160, -40, 30, 100, 4.1), "World: a far outlier is gated out");
        near(w.position()[0], p[0], 1e-9, "World: outlier does not move the estimate");
        check(w.sigmaIn(14.0) > s0 + 4, "World: uncertainty grows while unseen (drift)");
        near(w.bearingDeg(0, 20, 0, 0, 0), 0, 1.5, "World: bearing straight ahead");
        near(w.bearingDeg(0, 20, 90, 0, 0), -90, 1.5, "World: robot turned left 90 -> HIVE on the right");
        // Restart: the HIVE really is elsewhere (estimate was wrong) -> after maxConsecutiveRejects it restarts there.
        for (int i = 0; i < 8; i++) w.observe(160, -40, 30, 100, 5 + i * 0.1);
        near(w.position() == null ? 0 : 1, 0, 0, "World: after a restart it needs sightings again (not trusted on one)");
        for (int i = 0; i < 3; i++) w.observe(160, -40, 30, 100, 6 + i * 0.1);
        near(w.position()[0], 160, 1, "World: consistent new location wins after repeated rejects");
        // Localization reset: robot pose re-zeroed from (50,0,0) to (0,0,90) while still -> robot-frame bearing unchanged.
        double before = w.bearingDeg(50, 0, 0, 3, 0);
        w.localizationReset(new double[]{50, 0, 0}, new double[]{0, 0, 90});
        near(w.bearingDeg(0, 0, 90, 3, 0), before, 0.5, "World: localization reset transforms the HIVE (same bearing from the robot)");
        w.localizationReset(null, new double[]{0, 0, 0});
        check(!w.known(), "World: reset with an unknown old pose forgets (never keeps a wrong frame)");
        HiveWorldModel pr = new HiveWorldModel(new HiveWorldModel.Config());
        pr.prior(120, 0, 30);
        check(pr.known() && pr.sigmaIn(0) >= 12, "World: validated field prior is known but wide");
        pr.observe(110, 2, 30, 100, 0.1);
        check(pr.position()[0] < 120 && pr.position()[0] > 110, "World: sighting pulls a prior toward reality");
    }

    static void deduper() {
        FrameDeduper d = new FrameDeduper();
        List<TagObservation> a = new ArrayList<TagObservation>();
        a.add(new TagObservation(1, 0, 0, 1, 2, 50, 0));
        check(d.isNew(a, 1.000, 77), "Dedupe: first frame new");
        check(!d.isNew(a, 1.020, 77), "Dedupe: same frame id = same image even if the capture estimate moved");
        check(d.isNew(a, 1.000, 78), "Dedupe: new frame id = new image even with identical content");
    }

    static void targeting() {
        CameraGeometry g = Phase2VisionScenarios.geo();
        double up = Phase2VisionScenarios.UP_TILT, down = Phase2VisionScenarios.DOWN_TILT;
        // Competition: UNKNOWN alliance targets nothing.
        HiveTargeting c = new HiveTargeting(new HiveTargeting.Config(), Phase2VisionScenarios.cal(true));
        double t = 0;
        HiveTargeting.Result r = null;
        for (int i = 0; i < 6; i++) { t += 0.05; r = c.update(Phase2VisionScenarios.frame(g, 0, 0, 0, 0, up, down, null, t - 0.02), t - 0.02, t, Phase2VisionScenarios.still(t, 0), new double[]{0, 0, 0, 0}, true, AllianceColor.UNKNOWN); }
        check(!Double.isFinite(r.turretAngleDeg) && !r.shootable && r.notShootableWhy.contains("alliance"), "Targeting: competition + UNKNOWN alliance -> no target");
        HiveTargeting.Config tc = new HiveTargeting.Config();
        tc.competition = false;
        HiveTargeting tune = new HiveTargeting(tc, Phase2VisionScenarios.cal(true));
        r = tune.update(Phase2VisionScenarios.frame(g, 0, 0, 0, 0, up, down, null, 1), 1, 1.01, Phase2VisionScenarios.still(1, 0), new double[]{0, 0, 0, 0}, true, AllianceColor.UNKNOWN);
        check(Double.isFinite(r.turretAngleDeg), "Targeting: tuning OpModes may aim with UNKNOWN alliance");

        // Implausible ranges are dropped.
        HiveTargeting ir = new HiveTargeting(new HiveTargeting.Config(), Phase2VisionScenarios.cal(true));
        List<TagObservation> far = new ArrayList<TagObservation>();
        for (TagObservation o : Phase2VisionScenarios.frame(g, 0, 0, 0, 0, up, down, null, 2)) far.add(new TagObservation(o.id, o.txDeg, o.tyDeg, o.xIn * 10, o.yIn * 10, o.zIn * 10, o.timeSec));
        r = ir.update(far, 2, 2.01, Phase2VisionScenarios.still(2, 0), new double[]{0, 0, 0, 0}, true, AllianceColor.RED);
        check(!Double.isFinite(r.turretAngleDeg) && r.rejectedTags >= 8, "Targeting: implausible tag ranges rejected (" + r.rejectedTags + ")");

        // Conflict: established FAR_UP, then a frame says both clusters are up -> shots inhibited at once.
        HiveTargeting h = new HiveTargeting(new HiveTargeting.Config(), Phase2VisionScenarios.cal(true));
        PoseHistory hist = new PoseHistory(200);
        t = 10;
        for (int i = 0; i < 8; i++) { t += 0.05; hist.add(t, 0, 0, 0, 0); r = h.update(Phase2VisionScenarios.frame(g, 0, 0, 0, 0, up, down, null, t - 0.02), t - 0.02, t, hist, new double[]{0, 0, 0, 0}, true, AllianceColor.RED); }
        check(r.shootable, "Targeting: baseline shootable: " + r.notShootableWhy);
        check(r.hiveKnown && Double.isFinite(r.predictedTurretDeg), "Targeting: world model predicts the bearing: " + r.world);
        near(r.predictedTurretDeg, r.turretAngleDeg, 8, "Targeting: predicted bearing close to the observed cluster bearing");
        t += 0.05; hist.add(t, 0, 0, 0, 0);
        r = h.update(Phase2VisionScenarios.frame(g, 0, 0, 0, 0, up, up, null, t - 0.02), t - 0.02, t, hist, new double[]{0, 0, 0, 0}, true, AllianceColor.RED);
        check(r.conflict && !r.shootable, "Targeting: one contradicting frame inhibits shots immediately: " + r.notShootableWhy);
        t += 0.05; hist.add(t, 0, 0, 0, 0);
        r = h.update(Phase2VisionScenarios.frame(g, 0, 0, 0, 0, up, down, null, t - 0.02), t - 0.02, t, hist, new double[]{0, 0, 0, 0}, true, AllianceColor.RED);
        check(!r.shootable, "Targeting: one agreeing frame is not enough to clear a conflict");
        for (int i = 0; i < 3; i++) { t += 0.05; hist.add(t, 0, 0, 0, 0); r = h.update(Phase2VisionScenarios.frame(g, 0, 0, 0, 0, up, down, null, t - 0.02), t - 0.02, t, hist, new double[]{0, 0, 0, 0}, true, AllianceColor.RED); }
        check(r.shootable && !r.conflict, "Targeting: consistent frames clear the conflict: " + r.notShootableWhy);

        // Out of view: predicted bearing still available for pre-aim; never a shot permit by itself.
        t += 10; hist.add(t, 0, 0, 0, 0);
        r = h.update(new ArrayList<TagObservation>(), t - 10, t, hist, new double[]{0, 0, 0, 0}, true, AllianceColor.RED);
        check(Double.isFinite(r.predictedTurretDeg) && Double.isFinite(r.searchTurretDeg) && !r.shootable, "Targeting: out of view past memory -> predicted bearing for search, no shot");
        // Localization reset: the predicted bearing from the same physical spot is unchanged.
        double before = r.predictedTurretDeg;
        h.localizationReset(new double[]{0, 0, 0}, new double[]{30, 10, 45});
        r = h.update(new ArrayList<TagObservation>(), t - 10, t + 0.01, hist, new double[]{30, 10, 45, 0}, true, AllianceColor.RED);
        near(r.predictedTurretDeg, before, 0.5, "Targeting: localization reset keeps the HIVE where it physically is");

        // Partial cluster from a fresh start (no learned offsets, no plane): not shootable.
        HiveTargeting p = new HiveTargeting(new HiveTargeting.Config(), Phase2VisionScenarios.cal(true));
        double tp = 50;
        PoseHistory ph = new PoseHistory(200);
        for (int i = 0; i < 8; i++) { tp += 0.05; ph.add(tp, 0, 0, 0, 0); r = p.update(Phase2VisionScenarios.frame(g, 0, 0, 0, 0, up, down, new boolean[]{true, true, false, false}, tp - 0.02), tp - 0.02, tp, ph, new double[]{0, 0, 0, 0}, true, AllianceColor.RED); }
        check(!r.shootable, "Targeting: partial cluster with no learned centre is never shootable: " + r.notShootableWhy);
    }

    static void normals() {
        double[] n = TagObservation.normalFromYpr(0, 0, 0, "+Z");
        near(n[2], 1, 1e-9, "Normal: identity orientation keeps the axis");
        n = TagObservation.normalFromYpr(90, 0, 0, "+X");
        near(n[1], 1, 1e-9, "Normal: yaw 90 turns +X into +Y");
        check(TagObservation.normalFromYpr(0, 0, 0, "") == null, "Normal: no validated axis -> no normal");
    }
}
