package org.firstinspires.ftc.teamcode.vision.hive;

import org.firstinspires.ftc.teamcode.match.AllianceColor;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Where to shoot, shared by TeleOp and both autos. Pure logic. Replaces {@code HiveTargetSelector} in match code.
 *
 * <p>Per NEW Limelight frame ({@link FrameDeduper}; repeated reads of one image are ignored):
 * <ol>
 *   <li>Every tag of OUR alliance (others are ignored) goes through the full {@link CameraGeometry} transform, using
 *       the turret angle and robot heading at the frame's CAPTURE time ({@link PoseHistory}), into the robot frame.</li>
 *   <li>Tags are grouped by CELL cluster. With 3 or more tags of a cluster, the cluster's plane is fitted: its normal
 *       gives the cluster's tilt (HIVE orientation) and the in-plane offsets of each tag are learned, so later frames
 *       with only 1 or 2 tags still give the SAME cluster centre. A target never jumps because a tag appears or
 *       disappears.</li>
 *   <li>HIVE orientation ({@link HiveState}): each cluster's tilt is compared with the tilt taught for "this CELL up"
 *       and "this CELL down"; a tilt in between is TIPPING. Relative height of both clusters (when both are seen) is a
 *       second vote. A change needs {@link #VOTES_TO_CHANGE} unique frames over {@link #MIN_CHANGE_SEC}; tipping
 *       evidence in {@link #TIPPING_FRAMES} unique frames pauses shooting at once.</li>
 *   <li>Aim point: the observed cluster centre plus the taught offset to the UPWARD CELL's opening for this state.
 *       Stored in field coordinates (needs localization) so it can be aimed at between frames and while out of view
 *       (bounded by {@link Config#memorySec}); cleared when the HIVE state changes.</li>
 *   <li>The HIVE's rough field position is kept all match, so with no tag in view the turret can turn toward where the
 *       HIVE is ({@link Result#searchTurretDeg}) instead of sitting still. Never a blind sweep.</li>
 * </ol>
 */
public final class HiveTargeting {
    public static final int VOTES_TO_CHANGE = 4, TIPPING_FRAMES = 2;
    public static final double MIN_CHANGE_SEC = 0.25, HEIGHT_MARGIN_IN = 4;

    public enum Source { NONE, CAMERA, MEMORY }

    public static final class Config {
        /** Aim at a remembered aim point for this long after the last sighting (needs localization). */
        public double memorySec = 8;
        /** Shots need a sighting (camera, or memory refreshed by the camera) at most this old. */
        public double shotMaxAgeSec = 0.6;
        /** A known HIVE state stays "fresh" this long without a confirming frame. */
        public double stateFreshSec = 4;
        /** Frames older than this are ignored. */
        public double maxFrameAgeSec = 0.2;
        /** Competition: an UNKNOWN alliance targets nothing (tuning OpModes may turn this off). */
        public boolean competition = true;
        /** Tag ranges outside this window are implausible (bad pose solve) and ignored, inches. */
        public double minRangeIn = 6, maxRangeIn = 200;
        /** Contradicting frames that inhibit shooting at once (a credible tip / conflict), and agreeing frames to clear it. */
        public int conflictFrames = 2, clearConflictFrames = 2;
        public final HiveWorldModel.Config world = new HiveWorldModel.Config();
    }

    public static final class Result {
        public HiveState state = HiveState.UNKNOWN;
        public boolean stateFresh;
        public HiveTagMap.Cell upCell, observedCell;
        public int tags;
        public Source source = Source.NONE;
        /** Turret angle (deg, + left) that points the shooter at the aim point NOW; NaN if none. */
        public double turretAngleDeg = Double.NaN;
        /** Turret angle toward the HIVE's remembered rough position when there is no aim point; NaN if never seen. */
        public double searchTurretDeg = Double.NaN;
        /** Horizontal distance turret pivot -> aim point, inches; legacy 3D camera-to-tag range (shot table index). */
        public double horizontalIn = Double.NaN, tagRangeIn = Double.NaN;
        public double ageSec = Double.NaN;
        public boolean aimPointCalibrated;
        /** All shot conditions this class owns are met. {@link #notShootableWhy} says which one is not. */
        public boolean shootable;
        public String notShootableWhy = "no target";
        /** Predicted turret angle toward the HIVE structure from the world model (always, when known); NaN if not. */
        public double predictedTurretDeg = Double.NaN, bearingSigmaDeg = Double.NaN;
        public boolean hiveKnown, conflict;
        /** Diagnostics: frames dropped for missing pose history, tags dropped as implausible / not ours. */
        public int uncompensatedFrames, rejectedTags;
        public String world = "";

        public String describe() {
            return String.format(Locale.US, "HIVE %s%s | %s %s (%d tags) | %s | %s",
                    state, stateFresh ? "" : " (stale)", source, observedCell == null ? "-" : observedCell, tags,
                    Double.isFinite(turretAngleDeg) ? String.format(Locale.US, "aim %.1f deg, %.0f in, %.0f ms", turretAngleDeg, horizontalIn, ageSec * 1000) : "no aim",
                    shootable ? "SHOOTABLE" : "hold: " + notShootableWhy);
        }
    }

    private final Config cfg;
    private HiveCalibration cal;
    private final FrameDeduper dedupe = new FrameDeduper();
    // Learned cluster geometry, per cell: normal in the FIELD-direction frame (heading only), in-plane tag offsets.
    private final double[][] normalField = new double[4][];
    private final double[][][] tagOffset = new double[4][4][];
    // HIVE state machine.
    private HiveState state = HiveState.UNKNOWN, voteFor;
    private int votes, tippingFrames;
    private double firstVoteAt, lastConfirmAt = Double.NEGATIVE_INFINITY;
    // Aim memory (field frame) and rough HIVE position.
    private double[] aimField, aimRobotAtCapture;
    private double aimTime = Double.NEGATIVE_INFINITY, aimHeadingAtCapture, legacyRange = Double.NaN;
    private HiveTagMap.Cell lastObserved;
    private int lastTags;
    private final HiveWorldModel world;
    private AllianceColor memoryAlliance;
    private int conflictCount, agreeAfterConflict, uncompensated, rejectedTags;
    private boolean conflict, partialUnlearned;

    public HiveTargeting(Config cfg, HiveCalibration cal) { this.cfg = cfg; this.cal = cal; this.world = new HiveWorldModel(cfg.world); }

    public HiveWorldModel world() { return world; }

    private int sightingSeq;
    private CameraPoseCorrector.Sighting lastSighting;

    /** The latest compensated HIVE sighting (odometry frame), for the camera position check; null if none yet. */
    public CameraPoseCorrector.Sighting lastSighting() { return lastSighting; }

    /** Localization was reset: transform (or forget) everything stored in the field frame (R05). */
    public void localizationReset(double[] oldPose, double[] newPose) {
        world.localizationReset(oldPose, newPose);
        if (aimField != null) {
            if (oldPose != null && newPose != null) aimField = CameraGeometry.robotToField(CameraGeometry.fieldToRobot(aimField, oldPose[0], oldPose[1], oldPose[2]), newPose[0], newPose[1], newPose[2]);
            else aimField = null;
        }
    }

    /** Setup 6 saved new values: use them at once (no restart needed). */
    public void setCalibration(HiveCalibration c) { cal = c; forgetGeometry(); }

    public HiveCalibration calibration() { return cal; }

    public HiveState state() { return state; }

    public void forgetGeometry() {
        for (int i = 0; i < 4; i++) { normalField[i] = null; for (int k = 0; k < 4; k++) tagOffset[i][k] = null; }
        aimField = aimRobotAtCapture = null;
        world.forget();
    }

    /**
     * @param frame       this loop's Limelight tags (may repeat the last image)
     * @param captureSec  when the image was exposed (now - staleness)
     * @param history     pose and turret angle over the last second
     * @param robot       now: {x, y, headingDeg, turretDeg}; x/y may be NaN without localization
     * @param localized   robot x/y trustworthy (Pinpoint calibrated)
     */
    public Result update(List<TagObservation> frame, double captureSec, double nowSec, PoseHistory history, double[] robot,
                         boolean localized, AllianceColor alliance) {
        return update(frame, captureSec, Double.NaN, nowSec, history, robot, localized, alliance);
    }

    /** @param frameId the camera's own frame identity (Limelight result timestamp), NaN if unknown */
    public Result update(List<TagObservation> frame, double captureSec, double frameId, double nowSec, PoseHistory history, double[] robot,
                         boolean localized, AllianceColor alliance) {
        if (alliance != memoryAlliance) { aimField = aimRobotAtCapture = null; world.forget(); memoryAlliance = alliance; state = HiveState.UNKNOWN; conflict = false; }
        Result r = new Result();
        boolean allianceOk = !cfg.competition || alliance == AllianceColor.RED || alliance == AllianceColor.BLUE;
        boolean fresh = frame != null && !frame.isEmpty() && nowSec - captureSec <= cfg.maxFrameAgeSec;
        if (allianceOk && fresh && dedupe.isNew(frame, captureSec, frameId)) processFrame(frame, captureSec, nowSec, history, robot, localized, alliance);
        r.uncompensatedFrames = uncompensated;
        r.rejectedTags = rejectedTags;
        r.conflict = conflict;
        if (!allianceOk) { r.notShootableWhy = "alliance not picked: no target in competition"; return r; }

        r.state = state;
        r.stateFresh = state.known() && nowSec - lastConfirmAt <= cfg.stateFreshSec;
        r.upCell = state.upCell(alliance);
        r.observedCell = lastObserved;
        r.tags = lastTags;
        r.tagRangeIn = legacyRange;

        // Aim point now.
        double[] pointNow = null;
        double age = nowSec - aimTime;
        if (aimField != null && localized && finite(robot[0], robot[1], robot[2]) && age <= cfg.memorySec) {
            pointNow = CameraGeometry.fieldToRobot(aimField, robot[0], robot[1], robot[2]);
        } else if (aimRobotAtCapture != null && Double.isFinite(robot[2]) && age <= 1.0) {
            // No position: correct only for the heading change since the capture (fine for well under a second).
            double dh = Math.toRadians(robot[2] - aimHeadingAtCapture), c = Math.cos(-dh), s = Math.sin(-dh);
            pointNow = new double[]{aimRobotAtCapture[0] * c - aimRobotAtCapture[1] * s, aimRobotAtCapture[0] * s + aimRobotAtCapture[1] * c, aimRobotAtCapture[2]};
        }
        if (pointNow != null) {
            r.turretAngleDeg = cal.camera.turretAngleTo(pointNow);
            r.horizontalIn = Math.hypot(pointNow[0] - cal.camera.pivotForwardIn, pointNow[1] - cal.camera.pivotLeftIn);
            r.ageSec = age;
            r.source = age <= 0.25 ? Source.CAMERA : Source.MEMORY;
            r.aimPointCalibrated = aimCalibrated;
        }
        // World model: predicted bearing to the structure (pre-aim, reacquisition, unwind planning). Never a shot permit.
        if (world.known() && localized && finite(robot[0], robot[1], robot[2])) {
            r.hiveKnown = true;
            r.predictedTurretDeg = world.bearingDeg(robot[0], robot[1], robot[2], cal.camera.pivotForwardIn, cal.camera.pivotLeftIn);
            r.bearingSigmaDeg = world.bearingSigmaDeg(world.rangeIn(robot[0], robot[1], robot[2], cal.camera.pivotForwardIn, cal.camera.pivotLeftIn), nowSec);
            if (pointNow == null) r.searchTurretDeg = r.predictedTurretDeg;
        }
        r.world = world.describe(nowSec);

        // Shot conditions owned here.
        String why = "";
        if (pointNow == null) why = "no target";
        else if (r.ageSec > cfg.shotMaxAgeSec) why = String.format(Locale.US, "target last seen %.1f s ago", r.ageSec);
        else if (cal.requireKnownOrientation && state == HiveState.TIPPING) why = "HIVE tipping";
        else if (cal.requireKnownOrientation && conflict) why = "HIVE orientation conflict: waiting for fresh frames";
        else if (partialUnlearned && cal.requireAimPoint) why = "partial tag cluster, centre not learned yet: need one full view";
        else if (cal.requireKnownOrientation && !r.stateFresh) why = "HIVE orientation unknown";
        else if (cal.requireAimPoint && !r.aimPointCalibrated) why = "aim point not calibrated (Setup 6)";
        r.shootable = why.isEmpty();
        r.notShootableWhy = why.isEmpty() ? "" : why;
        return r;
    }

    private boolean aimCalibrated;

    private void processFrame(List<TagObservation> frame, double captureSec, double nowSec, PoseHistory history, double[] robot,
                              boolean localized, AllianceColor alliance) {
        double[] then = history == null ? null : history.at(captureSec);
        // R06: missing pose history must not masquerade as compensated tracking: the frame is dropped.
        if (then == null) { uncompensated++; return; }
        double turretThen = then[3], headingThen = Double.isFinite(then[2]) ? then[2] : 0;
        // Group our tags by cluster, in the robot frame at capture.
        List<List<double[]>> pts = new ArrayList<List<double[]>>();
        List<List<Integer>> ids = new ArrayList<List<Integer>>();
        double[] rangeSum = new double[4];
        for (int i = 0; i < 4; i++) { pts.add(new ArrayList<double[]>()); ids.add(new ArrayList<Integer>()); }
        if (!Double.isFinite(turretThen)) return;   // no turret angle at all: no target (caller passes 0 for a turret held straight)
        List<List<double[]>> normals = new ArrayList<List<double[]>>();
        for (int i = 0; i < 4; i++) normals.add(new ArrayList<double[]>());
        for (TagObservation t : frame) {
            if (!HiveTagMap.ours(t.id, alliance) || !t.has3d()) { if (HiveTagMap.cellOf(t.id) == null || !t.has3d()) rejectedTags++; continue; }
            double range = t.rangeIn();
            if (!(range >= cfg.minRangeIn && range <= cfg.maxRangeIn)) { rejectedTags++; continue; }   // implausible pose
            if (cal.singleTagNormalValidated && t.normalCam != null) {
                double[] d = cal.camera.cameraDirToTurret(t.normalCam[0], t.normalCam[1], t.normalCam[2]);
                double a = Math.toRadians(turretThen), ca = Math.cos(a), sa = Math.sin(a);
                normals.get(HiveTagMap.cellOf(t.id).ordinal()).add(new double[]{d[0] * ca - d[1] * sa, d[0] * sa + d[1] * ca, d[2]});
            }
            int c = HiveTagMap.cellOf(t.id).ordinal();
            pts.get(c).add(cal.camera.turretToRobot(cal.camera.cameraToTurret(t.xIn, t.yIn, t.zIn), turretThen));
            ids.get(c).add(t.id - HiveTagMap.cellOf(t.id).firstId);
            rangeSum[c] += t.rangeIn();
        }
        double[] centroid = new double[4 * 3];
        boolean[] unlearned = new boolean[4];
        boolean[] seen = new boolean[4];
        int votesFar = 0, votesAud = 0, tipping = 0;
        HiveTagMap.Cell best = null;
        int bestN = 0;
        for (HiveTagMap.Cell cell : HiveTagMap.Cell.values()) {
            int c = cell.ordinal();
            List<double[]> p = pts.get(c);
            if (p.isEmpty()) continue;
            double[] n = p.size() >= 3 ? fitNormal(p) : meanNormal(normals.get(c), p);
            if (n != null) normalField[c] = rotate(n, headingThen);            // remember (heading-only frame)
            double[] nRobot = n != null ? n : normalField[c] != null ? rotate(normalField[c], -headingThen) : null;
            double[] centre = centre(p, ids.get(c), nRobot, c, n != null && p.size() >= 3);
            if (centre == null) continue;
            unlearned[c] = lastCentreUnlearned;
            seen[c] = true;
            System.arraycopy(centre, 0, centroid, 3 * c, 3);
            if (p.size() > bestN || (p.size() == bestN && cell == lastObserved)) { best = cell; bestN = p.size(); }
            // Orientation evidence from this cluster's tilt.
            if (n != null && cal.tiltTaught(cell)) {
                double tilt = Math.toDegrees(Math.asin(Math.max(-1, Math.min(1, n[2]))));
                double up = cal.tiltUp(cell), down = cal.tiltDown(cell), tol = cal.tiltToleranceDeg;
                boolean isUp = Math.abs(tilt - up) <= tol, isDown = Math.abs(tilt - down) <= tol;
                boolean between = !isUp && !isDown && (tilt - up) * (tilt - down) < 0;
                if (isUp) { if (HiveState.isFar(cell)) votesFar++; else votesAud++; }
                else if (isDown) { if (HiveState.isFar(cell)) votesAud++; else votesFar++; }
                else if (between) tipping++;
            }
        }
        // Height evidence: both of our clusters in view.
        for (HiveTagMap.Cell cell : HiveTagMap.Cell.values()) {
            HiveTagMap.Cell other = cell.partner();
            if (!cal.camera.has3d() || !HiveState.isFar(cell) || !seen[cell.ordinal()] || !seen[other.ordinal()]) continue;
            double dz = centroid[3 * cell.ordinal() + 2] - centroid[3 * other.ordinal() + 2];
            if (dz > HEIGHT_MARGIN_IN) votesFar++;
            else if (dz < -HEIGHT_MARGIN_IN) votesAud++;
        }
        voteState(votesFar, votesAud, tipping, nowSec);
        if (best == null) return;
        lastObserved = best;
        lastTags = bestN;
        partialUnlearned = unlearned[best.ordinal()];
        legacyRange = rangeSum[best.ordinal()] / bestN;

        // Rough HIVE position (all match): any of our clusters.
        if (localized && finite(then[0], then[1])) {
            double[] f = CameraGeometry.robotToField(new double[]{centroid[3 * best.ordinal()], centroid[3 * best.ordinal() + 1], centroid[3 * best.ordinal() + 2]}, then[0], then[1], headingThen);
            world.observe(f[0], f[1], f[2], legacyRange, captureSec);
            CameraPoseCorrector.Sighting s = new CameraPoseCorrector.Sighting();
            s.seq = ++sightingSeq; s.cell = best.ordinal(); s.tags = bestN; s.state = state; s.conflict = conflict;
            s.fx = f[0]; s.fy = f[1]; s.rangeIn = legacyRange; s.captureSec = captureSec;
            lastSighting = s;
        }
        // Aim point for the UP cell's opening.
        int b = best.ordinal();
        double[] c3 = {centroid[3 * b], centroid[3 * b + 1], centroid[3 * b + 2]};
        double[] nRobot = normalField[b] != null ? rotate(normalField[b], -headingThen) : null;
        double[] off = cal.aimOffset(best, state);
        double[] aim = c3;
        aimCalibrated = false;
        if (off != null && nRobot != null && cal.camera.has3d()) {
            double[] h = horizontalAlong(nRobot), d = horizontalNormal(nRobot);
            if (h != null && d != null) {
                aim = new double[]{c3[0] + off[0] * h[0] + off[1] * d[0], c3[1] + off[0] * h[1] + off[1] * d[1], c3[2]};
                aimCalibrated = true;
            }
        }
        aimRobotAtCapture = aim;
        aimHeadingAtCapture = headingThen;
        aimTime = captureSec;
        aimField = localized && finite(then[0], then[1]) ? CameraGeometry.robotToField(aim, then[0], then[1], headingThen) : null;
    }

    private void voteState(int far, int aud, int tipping, double now) {
        if (tipping > 0 && far == 0 && aud == 0) {
            if (++tippingFrames >= TIPPING_FRAMES && state != HiveState.TIPPING) { state = HiveState.TIPPING; aimField = aimRobotAtCapture = null; }
            if (state.known()) markConflict();   // one tipping frame already inhibits shooting
            return;
        }
        tippingFrames = 0;
        HiveState says = far > aud ? HiveState.FAR_UP : aud > far ? HiveState.AUDIENCE_UP : null;
        if (far > 0 && aud > 0) markConflict();   // the same frame says both: credible conflict
        if (says == null) return;
        if (says == state) {
            // Agreeing frames clear a conflict only after enough of them; old votes never mask new contradictions.
            if (conflict && ++agreeAfterConflict < cfg.clearConflictFrames) return;
            conflict = false; conflictCount = 0; agreeAfterConflict = 0;
            lastConfirmAt = now; voteFor = null; votes = 0; return;
        }
        if (state.known()) markConflict();
        if (says != voteFor) { voteFor = says; votes = 0; firstVoteAt = now; }
        if (++votes >= VOTES_TO_CHANGE && now - firstVoteAt >= MIN_CHANGE_SEC) {
            state = says;
            lastConfirmAt = now;
            votes = 0;
            voteFor = null;
            aimField = aimRobotAtCapture = null;   // the opening moved: never keep aiming at the old one
            conflict = false; conflictCount = 0; agreeAfterConflict = 0;
        }
    }

    private void markConflict() {
        agreeAfterConflict = 0;
        if (++conflictCount >= 1) conflict = true;   // shooting inhibited at once; a new state still needs VOTES_TO_CHANGE
        lastConfirmAt = Double.NEGATIVE_INFINITY;   // the old state is no longer "fresh"
    }

    /** Cluster centre from the visible tags; learns each tag's in-plane offset when the plane is known. */
    private boolean lastCentreUnlearned;

    private double[] centre(List<double[]> p, List<Integer> id, double[] n, int cell, boolean fitted) {
        lastCentreUnlearned = p.size() < 4 && (n == null || horizontalAlong(n) == null);
        double[] mean = new double[3];
        for (double[] q : p) for (int k = 0; k < 3; k++) mean[k] += q[k] / p.size();
        double[] h = n == null ? null : horizontalAlong(n), v = (n == null || h == null) ? null : cross(n, h);
        if (h == null || v == null) return mean;
        if (fitted && p.size() == 4) {
            for (int i = 0; i < p.size(); i++) {
                double[] d = sub(p.get(i), mean);
                double[] o = {dot(d, h), dot(d, v)};
                int k = id.get(i);
                if (tagOffset[cell][k] == null) tagOffset[cell][k] = o;
                else for (int j = 0; j < 2; j++) tagOffset[cell][k][j] += 0.2 * (o[j] - tagOffset[cell][k][j]);
            }
            return mean;
        }
        // Fewer tags: use the learned offsets so the centre does not move with which tags are visible.
        double[] c = new double[3];
        int used = 0;
        for (int i = 0; i < p.size(); i++) {
            double[] o = tagOffset[cell][id.get(i)];
            if (o == null) continue;
            for (int k = 0; k < 3; k++) c[k] += p.get(i)[k] - o[0] * h[k] - o[1] * v[k];
            used++;
        }
        if (used == 0) { lastCentreUnlearned = p.size() < 4; return mean; }
        for (int k = 0; k < 3; k++) c[k] /= used;
        return c;
    }

    /** Mean of validated single-tag normals (robot frame), oriented toward the robot; null if none. */
    static double[] meanNormal(List<double[]> ns, List<double[]> pts) {
        if (ns == null || ns.isEmpty()) return null;
        double[] m = new double[3], c = new double[3];
        for (double[] n : ns) for (int k = 0; k < 3; k++) m[k] += n[k];
        for (double[] q : pts) for (int k = 0; k < 3; k++) c[k] += q[k];
        if (dot(m, c) > 0) for (int k = 0; k < 3; k++) m[k] = -m[k];
        double len = Math.sqrt(dot(m, m));
        return len < 1e-6 ? null : new double[]{m[0] / len, m[1] / len, m[2] / len};
    }

    /** Plane normal of 3+ points, oriented toward the robot (the camera is near the origin). */
    public static double[] fitNormal(List<double[]> p) {
        double[] mean = new double[3];
        for (double[] q : p) for (int k = 0; k < 3; k++) mean[k] += q[k] / p.size();
        double[] n = new double[3];
        for (int i = 0; i < p.size(); i++) for (int j = i + 1; j < p.size(); j++) for (int k = j + 1; k < p.size(); k++) {
            double[] c = cross(sub(p.get(j), p.get(i)), sub(p.get(k), p.get(i)));
            if (dot(c, mean) > 0) c = new double[]{-c[0], -c[1], -c[2]};
            for (int m = 0; m < 3; m++) n[m] += c[m];
        }
        double len = Math.sqrt(dot(n, n));
        if (len < 1e-6) return null;
        return new double[]{n[0] / len, n[1] / len, n[2] / len};
    }

    /** Unit horizontal vector lying in the cluster plane. */
    static double[] horizontalAlong(double[] n) {
        double[] h = {-n[1], n[0], 0};   // n x Z
        double len = Math.hypot(h[0], h[1]);
        return len < 1e-3 ? null : new double[]{h[0] / len, h[1] / len, 0};
    }

    /** Unit horizontal part of the normal (toward the camera). */
    static double[] horizontalNormal(double[] n) {
        double len = Math.hypot(n[0], n[1]);
        return len < 1e-3 ? null : new double[]{n[0] / len, n[1] / len, 0};
    }

    private static double[] rotate(double[] v, double deg) {
        double a = Math.toRadians(deg), c = Math.cos(a), s = Math.sin(a);
        return new double[]{v[0] * c - v[1] * s, v[0] * s + v[1] * c, v[2]};
    }

    private static double[] sub(double[] a, double[] b) { return new double[]{a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }

    private static double dot(double[] a, double[] b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

    private static double[] cross(double[] a, double[] b) { return new double[]{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }

    private static boolean finite(double... v) { for (double d : v) if (!Double.isFinite(d)) return false; return true; }

    /** Normal tilt above horizontal of the given cluster's last fit, deg (Setup 6 teaching), NaN if none. */
    public double lastTiltDeg(HiveTagMap.Cell c) {
        double[] n = normalField[c.ordinal()];
        return n == null ? Double.NaN : Math.toDegrees(Math.asin(Math.max(-1, Math.min(1, n[2]))));
    }
}
