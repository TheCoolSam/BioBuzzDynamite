package org.firstinspires.ftc.teamcode.scoring;

import java.util.Locale;

/**
 * M5: one row about 10 times a second while a shot button is held, and one for every ball that leaves, with the
 * robot's motion, the distance, the aim and what the gate said. Pure logic: the OpMode writes {@link #toCsv()} to the
 * Control Hub every few seconds, off the loop thread (not only at the end, so a crash or a pulled battery keeps most
 * of it).
 *
 * <p>Pull it after practice: {@code adb pull /sdcard/FIRST/settings/biobuzz_shotlog_attempts_<id>.csv}, or the file browser in
 * the REV Hardware Client. Rows with fired=1 are released balls; a CALL row right after one is driver 2's call for it (made/missed/long/...).
 * Fitting the moving-shot correction: compare outcome with speed, lead and flight time.
 */
public final class ShotAttemptLog {
    public static final String HEADER = "time_s,mode,moving,moving_on,speed_fwd,speed_left,speed,accel,yaw_rate,yaw_accel,heading_deg,"
            + "distance_in,eff_distance_in,flight_s,lead_deg,turret_deg,target_bearing_deg,predicted_bearing_deg,aim_err_deg,target_src,target_age_ms,"
            + "rpm,rpm_target,plan_ok,plan_why,gate_ok,gate_why,fired,outcome";

    public static final class Row {
        public double timeSec, speedFwd, speedLeft, speed, accel, yawRate, yawAccel, headingDeg = Double.NaN;
        public double distanceIn = Double.NaN, effDistanceIn = Double.NaN, flightSec = Double.NaN, leadDeg, turretDeg = Double.NaN;
        public double targetBearingDeg = Double.NaN, predictedBearingDeg = Double.NaN, aimErrDeg = Double.NaN, targetAgeMs = Double.NaN, rpm = Double.NaN, rpmTarget = Double.NaN;
        public String mode = "", targetSrc = "", planWhy = "", gateWhy = "", outcome = "";
        public boolean moving, movingOn, planOk, gateOk, fired;

        String csv() {
            return String.format(Locale.US, "%.2f,%s,%d,%d,%.1f,%.1f,%.1f,%.0f,%.0f,%.0f,%.1f,%.1f,%.1f,%.3f,%.2f,%.1f,%.1f,%.1f,%.2f,%s,%.0f,%.0f,%.0f,%d,%s,%d,%s,%d,%s",
                    timeSec, mode, moving ? 1 : 0, movingOn ? 1 : 0, speedFwd, speedLeft, speed, accel, yawRate, yawAccel, headingDeg,
                    distanceIn, effDistanceIn, flightSec, leadDeg, turretDeg, targetBearingDeg, predictedBearingDeg, aimErrDeg, clean(targetSrc), targetAgeMs,
                    rpm, rpmTarget, planOk ? 1 : 0, clean(planWhy), gateOk ? 1 : 0, clean(gateWhy), fired ? 1 : 0, clean(outcome));
        }
    }

    private static String clean(String s) { return s == null ? "" : s.replace(',', ';').replace('\n', ' '); }

    private final StringBuilder text = new StringBuilder(HEADER).append('\n');
    private final int maxRows;
    private final double periodSec;
    private double lastRowSec = Double.NEGATIVE_INFINITY, lastFlushSec = Double.NEGATIVE_INFINITY;
    private boolean dirty;
    private int rows, dropped;

    /** @param maxRows rows kept while trying; released balls and calls are kept up to twice this (bounded memory). */
    public ShotAttemptLog(int maxRows, double periodSec) { this.maxRows = maxRows; this.periodSec = periodSec; }

    /** True when a row should be recorded now: a release always, otherwise at most once per period while trying. */
    public boolean due(double nowSec, boolean trying, boolean released) {
        return released || trying && nowSec - lastRowSec >= periodSec;
    }

    /** Appends one row (cheap: no file work here). When full, rows that did not fire are dropped first. */
    public void add(Row r) {
        lastRowSec = r.timeSec;
        if (rows >= (r.fired ? 2 * maxRows : maxRows)) { dropped++; return; }
        text.append(r.csv()).append('\n');
        rows++;
        dirty = true;
    }

    /** Driver 2's call for the last released ball, as its own CALL row (join it to the fired row above it). */
    public void outcome(double nowSec, String what) {
        if (rows >= 2 * maxRows) { dropped++; return; }
        Row r = new Row();
        r.timeSec = nowSec; r.mode = "CALL"; r.outcome = what;
        text.append(r.csv()).append('\n');
        rows++;
        dirty = true;
    }

    /** True when the file should be written now (changed, and at least this long since the last write). */
    public boolean flushDue(double nowSec, double everySec) { return dirty && nowSec - lastFlushSec >= everySec; }

    public void flushed(double nowSec) { dirty = false; lastFlushSec = nowSec; }

    public int size() { return rows; }

    public int dropped() { return dropped; }

    /** The whole file so far (a copy: safe to hand to a writer thread). */
    public String toCsv() { return text.toString(); }
}
