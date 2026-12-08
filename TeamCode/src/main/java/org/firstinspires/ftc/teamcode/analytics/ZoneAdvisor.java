package org.firstinspires.ftc.teamcode.analytics;

import java.util.Locale;

/**
 * Phase 3 R17: telemetry-only advice toward a better shooting position, from the MEASURED shot envelope and the
 * turret's margin. It never drives the robot and assumes nothing about opponents.
 */
public final class ZoneAdvisor {
    /**
     * @param rangeIn        current distance (same units as the envelope), NaN if unknown
     * @param envelope       {nearest, farthest} validated distances, null if none
     * @param turretDeg      measured turret angle; limitDeg the usable limit (positive)
     */
    public static String advise(double rangeIn, double[] envelope, double turretDeg, double limitDeg) {
        StringBuilder s = new StringBuilder();
        if (envelope != null && Double.isFinite(rangeIn)) {
            double mid = 0.5 * (envelope[0] + envelope[1]), half = 0.5 * (envelope[1] - envelope[0]);
            if (rangeIn < envelope[0]) s.append(String.format(Locale.US, "back up ~%.0f in", envelope[0] - rangeIn + 0.25 * half));
            else if (rangeIn > envelope[1]) s.append(String.format(Locale.US, "move ~%.0f in closer", rangeIn - envelope[1] + 0.25 * half));
            else if (Math.abs(rangeIn - mid) > 0.75 * half) s.append(rangeIn < mid ? "a little further back is safer" : "a little closer is safer");
        }
        if (Double.isFinite(turretDeg) && limitDeg > 0 && Math.abs(turretDeg) > 0.75 * limitDeg) {
            if (s.length() > 0) s.append("; ");
            s.append(turretDeg > 0 ? "turn the robot LEFT a bit (turret near its limit)" : "turn the robot RIGHT a bit (turret near its limit)");
        }
        return s.toString();
    }

    private ZoneAdvisor() { }
}
