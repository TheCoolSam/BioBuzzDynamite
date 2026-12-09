package org.firstinspires.ftc.teamcode.analytics;

import org.firstinspires.ftc.teamcode.vision.hive.TagObservation;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Phase 3 R18: bounded, allocation-light match recorder. Three ring buffers, written once at the end (no I/O in the
 * loop):
 * <ul>
 *   <li>SAMPLE rows (about 10 Hz): pose, speeds, turret, plan, target, shot plan, rpm, sequencer, battery, loop time.</li>
 *   <li>POSE rows (every loop): time, x, y, heading, turret - enough to rebuild the pose history for replay.</li>
 *   <li>FRAME rows (each new camera frame): capture time, frame id, tags (id, tx, ty, x, y, z).</li>
 * </ul>
 * One CSV with a record type in the first column, for desktop analysis and {@link VisionReplay}. A RELEASE is logged
 * as a release (with its evidence), never as a score.
 */
public final class MatchLog {
    /** Numeric sample columns, then the text ones. */
    public static final String[] SAMPLE_COLUMNS = {"t", "x", "y", "heading", "vFwd", "vLeft", "yawRate", "turret", "turretVel", "want", "targetAge", "range",
            "bearingSigma", "shotRpm", "shotHood", "shotLead", "shotAllowed", "rpm", "battery", "loopMs", "released",
            "plan", "targetSource", "hiveState", "seqState", "ballState", "faults", "evidence"};

    private final double[][] samples;
    private final String[][] sampleText;
    private final double[][] poses;
    private final String[] frames;
    private int sN, sHead, pN, pHead, fN, fHead;
    private double lastSampleT = Double.NEGATIVE_INFINITY;
    public double sampleEverySec = 0.1;
    private final String matchId;

    public MatchLog(String matchId, int sampleCapacity, int poseCapacity, int frameCapacity) {
        this.matchId = matchId;
        samples = new double[sampleCapacity][];
        sampleText = new String[sampleCapacity][];
        poses = new double[poseCapacity][];
        frames = new String[frameCapacity];
    }

    public String matchId() { return matchId; }

    /** True when a SAMPLE row is due now (always true when something important happened). */
    public boolean sampleDue(double t, boolean important) { return important || t - lastSampleT >= sampleEverySec; }

    /** @param numbers SAMPLE_COLUMNS minus the text ones, in order; text: plan, targetSource, hiveState, seqState, ballState, faults, evidence */
    public void sample(double t, double[] numbers, String[] text) {
        lastSampleT = t;
        samples[sHead] = numbers; sampleText[sHead] = text;
        sHead = (sHead + 1) % samples.length; sN = Math.min(sN + 1, samples.length);
    }

    public void pose(double t, double x, double y, double heading, double turret) {
        double[] row = poses[pHead];
        if (row == null) poses[pHead] = row = new double[5];
        row[0] = t; row[1] = x; row[2] = y; row[3] = heading; row[4] = turret;
        pHead = (pHead + 1) % poses.length; pN = Math.min(pN + 1, poses.length);
    }

    /** @param processedSec loop time at which the code used this frame (replay evaluates it then) */
    public void frame(double captureSec, double frameId, double processedSec, List<TagObservation> tags) {
        StringBuilder b = new StringBuilder();
        b.append(String.format(Locale.US, "%.4f,%.4f,%.4f", captureSec, frameId, processedSec));
        for (TagObservation o : tags) b.append(String.format(Locale.US, ",%d:%.3f:%.3f:%.3f:%.3f:%.3f", o.id, o.txDeg, o.tyDeg, o.xIn, o.yIn, o.zIn));
        frames[fHead] = b.toString();
        fHead = (fHead + 1) % frames.length; fN = Math.min(fN + 1, frames.length);
    }

    public int samples() { return sN; }

    public int poses() { return pN; }

    public int frames() { return fN; }

    public String toCsv() {
        StringBuilder b = new StringBuilder("#MATCH," + matchId + "\n#SAMPLE");
        for (String c : SAMPLE_COLUMNS) b.append(',').append(c);
        b.append("\n#POSE,t,x,y,heading,turret\n#FRAME,capture,frameId,processed,tags(id:tx:ty:x:y:z)...\n");
        for (int i = 0; i < pN; i++) {
            double[] r = poses[(pHead - pN + i + poses.length) % poses.length];
            b.append(String.format(Locale.US, "P,%.4f,%.3f,%.3f,%.3f,%.3f%n", r[0], r[1], r[2], r[3], r[4]));
        }
        for (int i = 0; i < fN; i++) b.append("F,").append(frames[(fHead - fN + i + frames.length) % frames.length]).append('\n');
        for (int i = 0; i < sN; i++) {
            int k = (sHead - sN + i + samples.length) % samples.length;
            b.append('S');
            for (double v : samples[k]) b.append(',').append(Double.isFinite(v) ? String.format(Locale.US, "%.4g", v) : "");
            for (String s : sampleText[k]) b.append(',').append(s == null ? "" : s.replace(',', ';'));
            b.append('\n');
        }
        return b.toString();
    }

    // ------------------------------------------------------------------ parsing (desktop / replay)
    public static List<double[]> parsePoses(String csv) {
        List<double[]> out = new ArrayList<double[]>();
        for (String line : csv.split("\n")) {
            if (!line.startsWith("P,")) continue;
            String[] v = line.split(",");
            out.add(new double[]{d(v[1]), d(v[2]), d(v[3]), d(v[4]), d(v[5])});
        }
        return out;
    }

    /** Frame = {captureSec, frameId} + tags. */
    public static final class Frame {
        public double captureSec, frameId, processedSec;
        public final List<TagObservation> tags = new ArrayList<TagObservation>();
    }

    public static List<Frame> parseFrames(String csv) {
        List<Frame> out = new ArrayList<Frame>();
        for (String line : csv.split("\n")) {
            if (!line.startsWith("F,")) continue;
            String[] v = line.split(",");
            Frame f = new Frame();
            f.captureSec = d(v[1]); f.frameId = d(v[2]); f.processedSec = d(v[3]);
            for (int i = 4; i < v.length; i++) {
                String[] t = v[i].split(":");
                f.tags.add(new TagObservation(Integer.parseInt(t[0]), d(t[1]), d(t[2]), d(t[3]), d(t[4]), d(t[5]), f.captureSec));
            }
            out.add(f);
        }
        return out;
    }

    private static double d(String s) { return s == null || s.isEmpty() || s.equals("NaN") ? Double.NaN : Double.parseDouble(s); }
}
