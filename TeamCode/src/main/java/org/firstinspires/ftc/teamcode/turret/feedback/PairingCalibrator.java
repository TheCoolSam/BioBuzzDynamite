package org.firstinspires.ftc.teamcode.turret.feedback;

import java.util.Locale;

/**
 * Setup 4d's measurements for the Axon + HexBore pairing, as pure logic. The Axon count (already calibrated in
 * Setup 4b, 2.5:1) is the ruler; the encoder is measured against it, so no physical angle marks are needed besides the
 * centre mark.
 *
 * <ol>
 *   <li>Centre: turret on its centre mark. Records the Axon reading and the raw encoder voltage.</li>
 *   <li>Band: jog the turret until the encoder has wrapped (jumped from its top to its bottom) at least once (at most 90 deg of turret at 4:1). Gives the
 *       encoder's voltage span; the centre voltage becomes the encoder's centre reading.</li>
 *   <li>Ratio: start, jog at least 60 deg, finish. Encoder turns moved / turret turns moved = the ratio, and its sign.</li>
 *   <li>Verify: jog across the travel; every loop the pair's answer is compared with the Axon count. Passes when the
 *       pair covered enough travel, always found a unique answer, and never disagreed by more than the tolerance.</li>
 * </ol>
 */
public final class PairingCalibrator {
    private final PairedTurretAngle.Config c;
    private double centreVolts = Double.NaN;
    private double lo = Double.POSITIVE_INFINITY, hi = Double.NEGATIVE_INFINITY, lastVolts = Double.NaN;
    private int wraps;
    private double unwrapLast = Double.NaN, encTurns, startEnc = Double.NaN, startDeg = Double.NaN;
    private double verifyLo = Double.POSITIVE_INFINITY, verifyHi = Double.NEGATIVE_INFINITY, verifyWorst;
    private int verifySolves, verifyFails;
    public double minRatioMoveDeg = 60, minVerifySpanDeg = 180;

    public PairingCalibrator(PairedTurretAngle.Config c) { this.c = c; }

    // ---------------------------------------------------------------- 1 centre
    /** Turret on its centre mark, still. Returns "" or why not. */
    public String centre(double axonFraction, double encVolts) {
        if (!Double.isFinite(axonFraction)) return "no Axon reading";
        if (!(Double.isFinite(encVolts) && encVolts > -0.05 && encVolts < 3.4)) return "no encoder reading (Analog Input configured? wired?)";
        c.axonZero = axonFraction;
        centreVolts = encVolts;
        if (c.encVoltsMax > c.encVoltsMin) c.encZero = PairedTurretAngle.encoderFraction(c, encVolts);
        c.verified = false;
        return "";
    }

    public boolean centred() { return Double.isFinite(centreVolts); }

    // ---------------------------------------------------------------- 2 band
    /** Every loop while jogging on the band step. */
    public void band(double volts) {
        if (!Double.isFinite(volts)) return;
        if (Double.isFinite(lastVolts) && Math.abs(volts - lastVolts) > 0.5 * Math.max(0.2, hi - lo)) wraps++;
        lo = Math.min(lo, volts); hi = Math.max(hi, volts);
        lastVolts = volts;
    }

    public boolean bandComplete() { return wraps >= 1 && hi - lo > 0.3; }

    /** Saves the band and (if centred) the encoder centre reading. Returns "" or why not. */
    public String saveBand() {
        if (!bandComplete()) return "keep jogging: need one wrap of the encoder (its reading jumps from top to bottom) (" + describeBand() + ")";
        c.encVoltsMin = lo; c.encVoltsMax = hi;
        if (centred()) c.encZero = PairedTurretAngle.encoderFraction(c, centreVolts);
        c.verified = false;
        return "";
    }

    public String describeBand() {
        return lo > hi ? "no readings" : String.format(Locale.US, "%.3f..%.3f V, %d wrap(s)", lo, hi, wraps);
    }

    // ---------------------------------------------------------------- 3 ratio
    /** Every loop: keeps the encoder's turns counted (needs the band). */
    public void track(double encVolts) {
        double f = PairedTurretAngle.encoderFraction(c, encVolts);
        if (!Double.isFinite(f)) return;
        if (Double.isNaN(unwrapLast)) { unwrapLast = f; encTurns = f; return; }
        double step = f - unwrapLast;
        step -= Math.floor(step + 0.5);
        encTurns += step;
        unwrapLast = f;
    }

    /** Start of the ratio move, at the Axon-counted turret angle now. */
    public String ratioStart(double turretDeg) {
        if (!(c.encVoltsMax > c.encVoltsMin)) return "measure the band first";
        if (!Double.isFinite(turretDeg)) return "no turret angle (centre step first)";
        startEnc = encTurns; startDeg = turretDeg;
        return "";
    }

    /** Live ratio estimate (encoder turns per turret turn, signed: + = same direction as LEFT), NaN until far enough. */
    public double ratioLive(double turretDeg) {
        if (!Double.isFinite(startDeg) || !Double.isFinite(turretDeg)) return Double.NaN;
        double moved = turretDeg - startDeg;
        if (Math.abs(moved) < minRatioMoveDeg) return Double.NaN;
        return (encTurns - startEnc) / (moved / 360);
    }

    /** Saves ratio + sign from the move. Returns "" or why not. */
    public String ratioFinish(double turretDeg) {
        double r = ratioLive(turretDeg);
        if (Double.isNaN(r)) return String.format(Locale.US, "jog at least %.0f deg from where you started", minRatioMoveDeg);
        if (Math.abs(r) < 0.5 || Math.abs(r) > 20) return String.format(Locale.US, "ratio %.2f is not believable: encoder slipping or the wrong input?", r);
        c.encRatio = Math.abs(r);
        c.encSign = r > 0 ? 1 : -1;
        c.verified = false;
        return "";
    }

    public String ratioStatus(double turretDeg) {
        if (!Double.isFinite(startDeg)) return "press Cross to start";
        double r = ratioLive(turretDeg);
        return Double.isNaN(r) ? String.format(Locale.US, "moved %.0f of %.0f deg", Math.abs(turretDeg - startDeg), minRatioMoveDeg)
                : String.format(Locale.US, "%.3f encoder turns per turret turn (%s): Cross saves", Math.abs(r), r > 0 ? "same direction" : "opposite direction");
    }

    // ---------------------------------------------------------------- 4 verify
    public void verifyReset() { verifyLo = Double.POSITIVE_INFINITY; verifyHi = Double.NEGATIVE_INFINITY; verifyWorst = 0; verifySolves = 0; verifyFails = 0; }

    /** Every loop while jogging on the verify step. */
    public PairedTurretAngle.Result verify(double countedDeg, double axonFraction, double encVolts) {
        PairedTurretAngle.Result r = PairedTurretAngle.solve(c, axonFraction, PairedTurretAngle.encoderFraction(c, encVolts));
        if (!Double.isFinite(countedDeg)) return r;
        verifySolves++;
        if (!r.ok) verifyFails++;
        else {
            verifyWorst = Math.max(verifyWorst, Math.abs(r.angleDeg - countedDeg));
            verifyLo = Math.min(verifyLo, countedDeg); verifyHi = Math.max(verifyHi, countedDeg);
        }
        return r;
    }

    public double verifySpanDeg() { return verifyHi > verifyLo ? verifyHi - verifyLo : 0; }

    /** "" if the verify run passes, else what is missing. */
    public String verifyVerdict() {
        if (!c.problems().isEmpty()) return c.problems().get(0);
        if (verifySolves < 50) return "jog across the travel";
        if (verifyFails > 0) return verifyFails + " readings had no unique answer: check wiring / zero, redo the band";
        if (verifyWorst > c.agreeDeg) return String.format(Locale.US, "worst disagreement %.1f deg is over %.1f: redo centre and ratio", verifyWorst, c.agreeDeg);
        if (verifySpanDeg() < minVerifySpanDeg) return String.format(Locale.US, "covered %.0f of %.0f deg", verifySpanDeg(), minVerifySpanDeg);
        return "";
    }

    /** Marks verified if the run passed. Returns "" or why not. */
    public String verifyFinish() {
        String v = verifyVerdict();
        if (v.isEmpty()) c.verified = true;
        return v;
    }

    public String verifyStatus() {
        return String.format(Locale.US, "%d readings, %d without an answer, worst %.1f deg, covered %.0f deg", verifySolves, verifyFails, verifyWorst, verifySpanDeg());
    }
}
