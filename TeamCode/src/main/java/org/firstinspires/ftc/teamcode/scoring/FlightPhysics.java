package org.firstinspires.ftc.teamcode.scoring;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Time of flight from the tuned shots, with no video and no stopwatch. Pure logic.
 *
 * <p>A shot that goes in passes the opening, {@link #RISE_IN} above the release point, at the table distance. With the
 * launch angle known (hood servo -> hood pitch from the Shot Map Wizard's two stops -> launch angle,
 * {@link LauncherSetup#launchRad}) there is exactly one flight time that does that, whatever the ball speed:
 * <pre>  t = sqrt( 2 (R tan(angle) - rise) / g )</pre>
 * No wheel slip and no rpm are needed. Air drag makes the real ball a little slower (about 5-15 % longer), and the
 * launch angles are CAD estimates, so the moving-shot learning (swipes while driving past the HIVE) scales the lead
 * on top of this. Without the hood stops (or a shot that would not reach the opening at that angle) the flight time
 * falls back to the wheel-speed estimate ({@link ShotMapSearch#flightSec}, slip 0.5).
 */
public final class FlightPhysics {
    public static final double G_IN_PER_S2 = 386.09;
    /** Opening height used by the Shot Map Wizard (35 in) minus the release height from CAD (10.9 in). */
    public static final double RISE_IN = 35.0 - LauncherSetup.RELEASE_HEIGHT_IN;
    public static final double WHEEL_DIAMETER_IN = 72.0 / 25.4, SLIP = 0.5;
    /** Distance between filled rows, inches. */
    public static final double STEP_IN = 6;

    public static final class Estimate {
        public double rangeIn, rpm, hood, launchDeg = Double.NaN, kinematicSec = Double.NaN, wheelSec = Double.NaN, sec = Double.NaN;
        /** "angle" (kinematics from the launch angle) or "wheel" (rpm and slip). */
        public String how = "";

        public String describe() {
            return String.format(Locale.US, "%.0f in: %.2f s (%s%s)", rangeIn, sec, how,
                    Double.isFinite(kinematicSec) && Double.isFinite(wheelSec) ? String.format(Locale.US, ", wheel says %.2f", wheelSec) : "");
        }
    }

    private FlightPhysics() { }

    /** Flight time to pass {@code riseIn} above the release at horizontal distance {@code rangeIn}; NaN if impossible. */
    public static double kinematicSec(double rangeIn, double launchRad, double riseIn) {
        if (!(rangeIn > 0) || !Double.isFinite(launchRad) || launchRad <= 0 || launchRad >= Math.PI / 2) return Double.NaN;
        double h = rangeIn * Math.tan(launchRad) - riseIn;
        return h > 0.5 ? Math.sqrt(2 * h / G_IN_PER_S2) : Double.NaN;
    }

    /**
     * @param launcher the Shot Map Wizard's hood stops (null = not measured: wheel estimate only)
     */
    public static Estimate estimate(LauncherSetup launcher, double rangeIn, double rpm, double hood) {
        Estimate e = new Estimate();
        e.rangeIn = rangeIn; e.rpm = rpm; e.hood = hood;
        double pitchDeg = launcher != null ? launcher.pitchDegForServo(hood) : (LauncherSetup.PITCH_MIN_DEG + LauncherSetup.PITCH_MAX_DEG) / 2;
        double launch = LauncherSetup.launchRad(Math.toRadians(pitchDeg));
        e.launchDeg = Math.toDegrees(launch);
        e.wheelSec = ShotMapSearch.flightSec(rangeIn, rpm, pitchDeg, WHEEL_DIAMETER_IN, SLIP);
        if (launcher != null) e.kinematicSec = kinematicSec(rangeIn, launch, RISE_IN);
        if (Double.isFinite(e.kinematicSec)) { e.sec = e.kinematicSec; e.how = "angle"; }
        else { e.sec = e.wheelSec; e.how = launcher == null ? "wheel, no hood stops" : "wheel"; }
        if (!(e.sec >= FlightTimeTable.MIN_SEC && e.sec <= FlightTimeTable.MAX_SEC)) e.sec = Double.NaN;
        return e;
    }

    /**
     * Fills the flight-time table for one ball over the tuned distances (every {@link #STEP_IN} inches between the
     * nearest and farthest shot, both ends included). Rows already in the table stay unless {@code replace}.
     *
     * @return the estimates that were written
     */
    public static List<Estimate> fill(ShotTable shots, BallType type, FlightTimeTable flights, LauncherSetup launcher, boolean replace) {
        List<Estimate> out = new ArrayList<Estimate>();
        double[] ends = shots.rangeEnds(type);
        if (ends == null) return out;
        if (replace) for (FlightTimeTable.Row r : new ArrayList<FlightTimeTable.Row>(flights.rows(type))) flights.remove(type, r.distanceIn);
        List<Double> at = new ArrayList<Double>();
        for (double d = ends[0]; d < ends[1] - 0.5; d += STEP_IN) at.add(d);
        at.add(ends[1]);
        for (double d : at) {
            if (!replace && near(flights, type, d)) continue;
            double[] s = shots.at(type, d);
            if (s == null) continue;
            Estimate e = estimate(launcher, d, s[0], s[1]);
            if (Double.isFinite(e.sec) && flights.put(type, d, e.sec)) out.add(e);
        }
        return out;
    }

    private static boolean near(FlightTimeTable t, BallType type, double d) {
        for (FlightTimeTable.Row r : t.rows(type)) if (Math.abs(r.distanceIn - d) < STEP_IN / 2) return true;
        return false;
    }
}
