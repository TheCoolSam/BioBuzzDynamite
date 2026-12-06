package org.firstinspires.ftc.teamcode.vision.hive;

import org.firstinspires.ftc.teamcode.match.AllianceColor;

import java.util.List;
import java.util.Locale;

/**
 * Picks WHICH CELL to aim at and keeps a lock on it. Pure logic: give it each Limelight frame's tags.
 * Shared by TeleOp and auto.
 *
 * <p>Rules:
 * <ol>
 *   <li>Only our alliance's tag IDs count ({@link HiveTagMap}); any other tag is ignored.</li>
 *   <li>Tags from a frame older than {@link #MAX_FRAME_AGE_SEC} are ignored, and an angle error is only given for
 *       the CURRENT frame: an old measurement never keeps driving the turret.</li>
 *   <li>A lock needs {@link #ACQUIRE_FRAMES} frames in a row on the same CELL. While locked, the other CELL being
 *       more central does not steal the lock.</li>
 *   <li>Lost for under {@link #REACQUIRE_SEC}: COASTING (lock kept, no error output). Longer: lock released.</li>
 *   <li>Which CELL is UP (the only one worth shooting, manual 10.5.1) is a belief built from many frames where both
 *       of our CELLs are visible: the higher one is up. It changes only after {@link #VOTES_TO_CHANGE} agreeing
 *       votes over at least {@link #MIN_VOTE_SPAN_SEC}, so one odd frame cannot switch targets. If our partner tips
 *       the HIVE, the belief flips and the lock moves to the new upward CELL.</li>
 *   <li>Without a measured camera pitch the belief stays UNKNOWN and any of our CELLs may be locked.</li>
 * </ol>
 */
public final class HiveTargetSelector {
    public static final double MAX_FRAME_AGE_SEC = 0.15, REACQUIRE_SEC = 0.8, MIN_VOTE_SPAN_SEC = 0.4, HEIGHT_MARGIN_IN = 4;
    public static final int ACQUIRE_FRAMES = 3, VOTES_TO_CHANGE = 6;

    public enum State { NO_TARGET, ACQUIRING, LOCKED, COASTING, TARGET_DOWN }

    public static final class Config {
        /** -1 when the image is upside down (Limelight mounted inverted). */
        public int cameraSign = 1;
        /** Camera points this many degrees LEFT of the turret's axis (measured; 0 if not). */
        public double cameraYawOffsetDeg = 0;
        /** Camera pitched up by this much, measured. NaN = unknown: no up/down belief. */
        public double cameraPitchDeg = Double.NaN;
    }

    public static final class Result {
        public State state = State.NO_TARGET;
        public HiveTagMap.Cell cell;
        /** Angle from the turret's axis to the target, deg, + = LEFT. NaN unless seen in this (fresh) frame. */
        public double errorDeg = Double.NaN;
        public double rangeIn = Double.NaN;
        /** Horizontal camera-to-target distance (needs the camera pitch), inches; NaN if unknown. */
        public double horizontalIn = Double.NaN;
        /** Age of the frame used, seconds; NaN without a frame. */
        public double ageSec = Double.NaN;
        public HiveTagMap.Cell upCell;
        /** Agreeing votes so far for changing the up/down belief (0 = no change pending). */
        public int pendingVotes;
        /** Locked, fresh, ours, and not known to be the downward CELL. */
        public boolean shootable;

        public String describe() {
            return String.format(Locale.US, "%s %s | err %s | %s | up: %s (change votes %d) | age %s", state, cell == null ? "-" : cell,
                    Double.isFinite(errorDeg) ? String.format(Locale.US, "%.1f deg", errorDeg) : "-",
                    Double.isFinite(rangeIn) ? String.format(Locale.US, "%.0f in", rangeIn) : "no range",
                    upCell == null ? "unknown" : upCell, pendingVotes, Double.isFinite(ageSec) ? String.format(Locale.US, "%.0f ms", ageSec * 1000) : "-");
        }
    }

    private final Config c;
    private HiveTagMap.Cell locked, candidate, up, voteFor;
    private int candidateFrames, votes;
    private double lastSeen = Double.NEGATIVE_INFINITY, firstVoteAt;

    public HiveTargetSelector(Config c) { this.c = c; }

    public void reset() { locked = candidate = null; candidateFrames = 0; }

    /** Which CELL is believed up (null = unknown). */
    public HiveTagMap.Cell upCell() { return up; }

    public Result update(List<TagObservation> frame, double nowSec, AllianceColor alliance) {
        Result r = new Result();
        // Average our tags per CELL, fresh frames only.
        HiveTagMap.Cell[] cells = HiveTagMap.Cell.values();
        double[] err = new double[4], range = new double[4], height = new double[4], age = new double[4];
        int[] n = new int[4], n3 = new int[4];
        if (frame != null) for (TagObservation t : frame) {
            if (!HiveTagMap.ours(t.id, alliance) || !Double.isFinite(t.txDeg) || !(nowSec - t.timeSec <= MAX_FRAME_AGE_SEC)) continue;
            int i = HiveTagMap.cellOf(t.id).ordinal();
            err[i] += -c.cameraSign * t.txDeg + c.cameraYawOffsetDeg;
            age[i] += nowSec - t.timeSec;
            n[i]++;
            if (t.has3d()) {
                range[i] += t.rangeIn();
                if (Double.isFinite(c.cameraPitchDeg)) height[i] += t.heightIn(c.cameraPitchDeg);
                n3[i]++;
            }
        }
        // Up/down belief: both CELLs of one HIVE in view with 3D poses.
        for (HiveTagMap.Cell a : cells) {
            HiveTagMap.Cell b = a.partner();
            if (a.ordinal() > b.ordinal() || !Double.isFinite(c.cameraPitchDeg) || n3[a.ordinal()] == 0 || n3[b.ordinal()] == 0) continue;
            if (alliance != AllianceColor.UNKNOWN && alliance != null && a.alliance != alliance) continue;
            double dh = height[a.ordinal()] / n3[a.ordinal()] - height[b.ordinal()] / n3[b.ordinal()];
            if (Math.abs(dh) < HEIGHT_MARGIN_IN) continue;
            vote(dh > 0 ? a : b, nowSec);
        }
        r.upCell = up;
        r.pendingVotes = voteFor == up ? 0 : votes;

        // Keep, switch, or acquire.
        if (locked != null && up == locked.partner()) {
            // Partner (or we) tipped the HIVE: our locked CELL is now down.
            if (n[up.ordinal()] > 0) { locked = up; lastSeen = nowSec; }
            else { r.state = State.TARGET_DOWN; r.cell = locked; return r; }
        }
        if (locked != null) {
            int i = locked.ordinal();
            if (n[i] > 0) lastSeen = nowSec;
            else if (nowSec - lastSeen > REACQUIRE_SEC) locked = null;
            else { r.state = State.COASTING; r.cell = locked; return r; }
        }
        if (locked == null) {
            HiveTagMap.Cell best = null;
            for (HiveTagMap.Cell cell : cells) {
                int i = cell.ordinal();
                if (n[i] == 0 || (up != null && cell == up.partner())) continue;
                if (best == null || (cell == up) || (best != up && Math.abs(err[i] / n[i]) < Math.abs(err[best.ordinal()] / n[best.ordinal()]))) best = cell;
            }
            if (best == null) { candidate = null; candidateFrames = 0; return r; }
            candidateFrames = best == candidate ? candidateFrames + 1 : 1;
            candidate = best;
            if (candidateFrames < ACQUIRE_FRAMES) { r.state = State.ACQUIRING; r.cell = best; return r; }
            locked = best;
            lastSeen = nowSec;
        }
        int i = locked.ordinal();
        r.state = State.LOCKED;
        r.cell = locked;
        r.errorDeg = err[i] / n[i];
        r.ageSec = age[i] / n[i];
        if (n3[i] > 0) {
            r.rangeIn = range[i] / n3[i];
            if (Double.isFinite(c.cameraPitchDeg)) {
                double h = height[i] / n3[i];
                r.horizontalIn = Math.sqrt(Math.max(0, r.rangeIn * r.rangeIn - h * h));
            }
        }
        r.shootable = up == null || up == locked;
        return r;
    }

    private void vote(HiveTagMap.Cell higher, double now) {
        if (higher == up) { voteFor = up; votes = 0; return; }
        if (higher != voteFor) { voteFor = higher; votes = 0; firstVoteAt = now; }
        votes++;
        if (votes >= VOTES_TO_CHANGE && now - firstVoteAt >= MIN_VOTE_SPAN_SEC) { up = higher; votes = 0; }
    }
}
