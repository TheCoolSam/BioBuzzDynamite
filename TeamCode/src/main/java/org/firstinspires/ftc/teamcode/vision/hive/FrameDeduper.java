package org.firstinspires.ftc.teamcode.vision.hive;

import java.util.List;

/**
 * The control loop runs faster than the camera, so the same Limelight image is read several times. Counting each
 * read as a new observation would make "6 agreeing votes" mean one picture. This says whether a frame is NEW: a
 * different capture time (beyond jitter) or different tag contents. Pure logic.
 */
public final class FrameDeduper {
    public static final double SAME_CAPTURE_SEC = 0.004;
    private double lastCapture = Double.NaN;
    private double lastSignature = Double.NaN;

    /** @return true if this frame was not seen before */
    public boolean isNew(List<TagObservation> frame, double captureSec) {
        double sig = signature(frame);
        boolean same = Double.isFinite(lastCapture) && Math.abs(captureSec - lastCapture) < SAME_CAPTURE_SEC && sig == lastSignature;
        if (!same) { lastCapture = captureSec; lastSignature = sig; }
        return !same;
    }

    private static double signature(List<TagObservation> frame) {
        double s = 0;
        if (frame != null) for (TagObservation t : frame) s = s * 31 + t.id * 1000.0 + t.txDeg * 7.0 + t.tyDeg * 3.0;
        return s;
    }
}
