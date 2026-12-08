package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.match.AllianceColor;
import org.firstinspires.ftc.teamcode.vision.hive.CameraGeometry;
import org.firstinspires.ftc.teamcode.vision.hive.HiveCalibration;
import org.firstinspires.ftc.teamcode.vision.hive.HiveState;
import org.firstinspires.ftc.teamcode.vision.hive.HiveTagMap;
import org.firstinspires.ftc.teamcode.vision.hive.HiveTargeting;
import org.firstinspires.ftc.teamcode.vision.hive.TagObservation;
import org.firstinspires.ftc.teamcode.vision.hive.VisionValidation;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Setup 6: HIVE vision. Everything the match code needs to call a CELL shootable, all MEASURED here. The turret is
 * held on its centre. Gamepad 1; L1/R1 change page; Options saves (and applies at once).
 *
 * <ol>
 *   <li>GEOMETRY: measure with a tape and an angle app. D-pad up/down picks a value, left/right changes it.
 *       Camera position is from the turret pivot (forward, left, up), pivot from the robot centre.</li>
 *   <li>ORIENTATION: put the HIVE (or a held tag) clearly LEFT of the turret, press Cross. If the code says RIGHT the
 *       "upside down" setting is flipped. Repeat on the RIGHT side: both must agree before it is VERIFIED.</li>
 *   <li>TILT: tags in view. Have the HIVE tipped so the CELL you see is UP, hold Square for 2 s; tip it DOWN, hold
 *       Circle. Both are needed for each side (the mirror side is used when one is missing).</li>
 *   <li>AIM POINT: with the HIVE state known, measure from the tag cluster's centre to the UP CELL's opening:
 *       sideways (D-pad left/right, left +) and depth (D-pad up/down, away from the robot +).</li>
 * </ol>
 */
@TeleOp(name = "Setup 6: Vision Calibration", group = "Setup")
public final class VisionCalibrationOpMode extends LinearOpMode {
    private static final String[] PAGES = {"1 GEOMETRY", "2 ORIENTATION", "3 TILT", "4 AIM POINT", "5 VALIDATE"};
    private static final String[] FIELDS = {"pitch up (deg)", "camera forward of pivot (in)", "camera left of pivot (in)", "camera up from pivot (in)",
            "yaw trim (deg, + = left)", "pivot forward of robot centre (in)", "pivot left of robot centre (in)"};
    private static final double[] STEPS = {0.5, 0.25, 0.25, 0.25, 0.25, 0.25, 0.25};

    private final boolean[] was = new boolean[24];
    // Page 5 (R11): mirror, single-tag normal, latency.
    private int valMode;
    private final double[] blueUp = nan4(), blueDown = nan4();
    private VisionValidation.NormalAxisFinder axisFinder = new VisionValidation.NormalAxisFinder();
    private VisionValidation.LatencyFinder latency = new VisionValidation.LatencyFinder();
    private double sweepStart = Double.NaN;
    private HiveCalibration cal;
    private int page, field;
    private String msg = "";
    private int orientLeftOk = 0, orientRightOk = 0;
    private double tiltSum;
    private int tiltN;

    @Override
    public void runOpMode() {
        cal = MatchSettings.hive();
        if (cal.revision != HiveCalibration.REVISION) cal = new HiveCalibration();
        List<String> missing = new ArrayList<String>();
        TurretSystem turret = new TurretSystem(hardwareMap, MatchSettings.turretSetup(), cal, missing);
        MatchOdometry odometry = new MatchOdometry(hardwareMap, MatchSettings.load(), missing, false);
        AllianceColor alliance = AllianceColor.RED;
        while (!isStarted() && !isStopRequested()) {
            turret.initLoop(getRuntime());
            if (press(9, gamepad1.y)) msg = turret.confirmCentre(getRuntime());
            telemetry.addLine("Turret on its centre mark" + (turret.needsCentreConfirm() ? ", then Triangle" : "") + ". START.");
            telemetry.addData("Missing", missing.isEmpty() ? "nothing" : missing);
            if (!msg.isEmpty()) telemetry.addData("Turret", msg);
            telemetry.update();
        }
        turret.start();
        double prev = getRuntime();
        while (opModeIsActive()) {
            double now = getRuntime(), dt = Math.max(0.001, now - prev);
            prev = now;
            odometry.update(now);
            if (gamepad1.x && gamepad1.back) alliance = AllianceColor.BLUE;
            if (gamepad1.b && gamepad1.back) alliance = AllianceColor.RED;
            if (press(0, gamepad1.left_bumper)) page = (page + PAGES.length - 1) % PAGES.length;
            if (press(1, gamepad1.right_bumper)) page = (page + 1) % PAGES.length;
            if (press(2, gamepad1.options)) {
                msg = BringUpStorage.write(HiveCalibration.FILE, cal.toText()) ? "SAVED and applied" : "SAVE FAILED: " + BringUpStorage.lastError();
                turret.targeting().setCalibration(cal);
            }
            TurretSystem.Request r = new TurretSystem.Request();
            r.nowSec = now; r.dt = dt; r.alliance = alliance; r.mode = TurretSystem.Mode.HOLD_CENTER;
            boolean sweeping = page == 4 && valMode == 2 && gamepad1.a && !gamepad1.back;
            if (sweeping) {
                // Latency test: turret sweeps +-~15 deg around centre while a still tag stays in view.
                if (Double.isNaN(sweepStart)) sweepStart = now;
                r.mode = TurretSystem.Mode.MANUAL;
                r.manualDegPerSec = 50 * Math.sin(2 * Math.PI * (now - sweepStart) / 1.2);
            } else sweepStart = Double.NaN;
            r.robotX = odometry.x(); r.robotY = odometry.y(); r.headingDeg = odometry.poseHeadingDeg(); r.localized = odometry.usable();
            TurretSystem.Aim aim = turret.update(r);
            HiveTargeting.Result t = aim.target;

            telemetry.addLine("=== " + PAGES[page] + " ===  (L1/R1 page, Options save; Create+Square/Circle alliance " + alliance + ")");
            telemetry.addData("Target", t.describe());
            switch (page) {
                case 0: geometry(); break;
                case 1: orientation(t); break;
                case 2: tilt(turret.targeting(), t); break;
                case 3: aimPoint(t); break;
                default: validate(turret, turret.targeting(), t, aim, now, sweeping); break;
            }
            List<String> p = cal.problems();
            telemetry.addData("Still needed", p.isEmpty() ? "nothing" : p.toString());
            if (!msg.isEmpty()) telemetry.addLine(">> " + msg);
            telemetry.update();
        }
        turret.stop();
    }

    private void geometry() {
        CameraGeometry g = cal.camera;
        if (press(3, gamepad1.dpad_down)) field = (field + 1) % FIELDS.length;
        if (press(4, gamepad1.dpad_up)) field = (field + FIELDS.length - 1) % FIELDS.length;
        int d = press(5, gamepad1.dpad_right) ? 1 : press(6, gamepad1.dpad_left) ? -1 : 0;
        if (d != 0) {
            double s = d * STEPS[field];
            switch (field) {
                case 0: g.pitchDeg = (Double.isFinite(g.pitchDeg) ? g.pitchDeg : 0) + s; break;
                case 1: g.camForwardIn += s; break;
                case 2: g.camLeftIn += s; break;
                case 3: g.camUpIn = (Double.isFinite(g.camUpIn) ? g.camUpIn : 0) + s; break;
                case 4: g.yawDeg += s; break;
                case 5: g.pivotForwardIn += s; break;
                default: g.pivotLeftIn += s; break;
            }
        }
        double[] v = {g.pitchDeg, g.camForwardIn, g.camLeftIn, g.camUpIn, g.yawDeg, g.pivotForwardIn, g.pivotLeftIn};
        for (int i = 0; i < FIELDS.length; i++)
            telemetry.addData((i == field ? "> " : "  ") + FIELDS[i], Double.isFinite(v[i]) ? String.format(Locale.US, "%.2f", v[i]) : "NOT MEASURED");
        telemetry.addData("Mounted upside down", g.upsideDown);
    }

    private void orientation(HiveTargeting.Result t) {
        telemetry.addLine("HIVE clearly LEFT of the turret: Cross. Clearly RIGHT: Circle. Both must agree.");
        telemetry.addData("Code sees the target at", Double.isFinite(t.turretAngleDeg) ? String.format(Locale.US, "%.1f deg %s", Math.abs(t.turretAngleDeg), t.turretAngleDeg >= 0 ? "LEFT" : "RIGHT") : "no target");
        boolean left = press(7, gamepad1.a), right = press(8, gamepad1.b);
        if ((left || right) && Double.isFinite(t.turretAngleDeg) && Math.abs(t.turretAngleDeg) > 5) {
            boolean agrees = left == t.turretAngleDeg > 0;
            if (!agrees) {
                cal.camera.upsideDown = !cal.camera.upsideDown;
                cal.camera.orientationVerified = false;
                orientLeftOk = orientRightOk = 0;
                msg = "Disagreed: 'upside down' flipped to " + cal.camera.upsideDown + ". Options to apply, then check both sides again.";
            } else {
                if (left) orientLeftOk++; else orientRightOk++;
                cal.camera.orientationVerified = orientLeftOk > 0 && orientRightOk > 0;
                msg = cal.camera.orientationVerified ? "Orientation VERIFIED (both sides). Options saves." : "Agrees. Now the other side.";
            }
        } else if (left || right) msg = "Need a target more than 5 deg to one side";
    }

    private void tilt(HiveTargeting targeting, HiveTargeting.Result t) {
        HiveTagMap.Cell c = t.observedCell;
        telemetry.addLine("Hold Square while the CELL you see is UP, Circle while it is DOWN (2 s each). Robot still.");
        for (HiveTagMap.Cell k : HiveTagMap.Cell.values())
            telemetry.addData(k.toString(), "up %s, down %s%s", fmt(cal.tiltUpDeg[k.ordinal()]), fmt(cal.tiltDownDeg[k.ordinal()]), cal.tiltTaught(k) ? " (taught)" : "");
        double now = c == null ? Double.NaN : targeting.lastTiltDeg(c);
        telemetry.addData("Tilt now", c == null ? "no cluster" : String.format(Locale.US, "%s %.1f deg", c, now));
        boolean up = gamepad1.x && !gamepad1.back, down = gamepad1.b && !gamepad1.back;
        if ((up || down) && c != null && Double.isFinite(now) && t.source == HiveTargeting.Source.CAMERA) { tiltSum += now; tiltN++; }
        if (!up && !down && tiltN > 0) {
            if (tiltN < 30) msg = "Only " + tiltN + " frames: hold longer";
            else if (c != null) {
                double mean = tiltSum / tiltN;
                if (was[10]) cal.tiltUpDeg[c.ordinal()] = mean; else cal.tiltDownDeg[c.ordinal()] = mean;
                msg = String.format(Locale.US, "%s %s tilt = %.1f deg (%d frames)", c, was[10] ? "UP" : "DOWN", mean, tiltN);
            }
            tiltSum = 0; tiltN = 0;
        }
        if (up || down) was[10] = up;
    }

    private void aimPoint(HiveTargeting.Result t) {
        HiveTagMap.Cell c = t.observedCell;
        HiveState s = t.state;
        telemetry.addLine("HIVE state must be known. Tape from the tag cluster centre to the UP CELL's opening.");
        telemetry.addLine("D-pad left/right: sideways (left +), D-pad up/down: depth (away +), 0.25 in steps. Cross clears.");
        if (c == null || s == null || !s.known()) { telemetry.addData("Need", "a cluster in view and a known HIVE state (page 3 first)"); return; }
        int k = s == HiveState.FAR_UP ? 0 : 1;
        double[] lat = cal.lateralIn[c.ordinal()], dep = cal.depthIn[c.ordinal()];
        if (press(5, gamepad1.dpad_left)) lat[k] = (Double.isFinite(lat[k]) ? lat[k] : 0) + 0.25;
        if (press(6, gamepad1.dpad_right)) lat[k] = (Double.isFinite(lat[k]) ? lat[k] : 0) - 0.25;
        if (press(4, gamepad1.dpad_up)) dep[k] = (Double.isFinite(dep[k]) ? dep[k] : 0) + 0.25;
        if (press(3, gamepad1.dpad_down)) dep[k] = (Double.isFinite(dep[k]) ? dep[k] : 0) - 0.25;
        if (press(7, gamepad1.a)) { lat[k] = Double.NaN; dep[k] = Double.NaN; }
        telemetry.addData("Editing", "%s seen, %s", c, s);
        telemetry.addData("Sideways / depth", "%s / %s in", fmt(lat[k]), fmt(dep[k]));
        telemetry.addData("Shootable now", t.shootable ? "YES" : "no: " + t.notShootableWhy);
    }

    /** Page 5: the R06 extras stay OFF until measured here. D-pad left/right picks the test. */
    private void validate(TurretSystem turret, HiveTargeting targeting, HiveTargeting.Result t, TurretSystem.Aim aim, double now, boolean sweeping) {
        if (press(11, gamepad1.dpad_right)) valMode = (valMode + 1) % 3;
        if (press(12, gamepad1.dpad_left)) valMode = (valMode + 2) % 3;
        String[] names = {"MIRROR (BLUE uses RED teaching)", "SINGLE-TAG NORMAL", "LATENCY"};
        telemetry.addData("Test", "%s   (D-pad left/right)", names[valMode]);
        if (valMode == 0) {
            telemetry.addLine("Alliance BLUE (Create+Square). BLUE cluster in view. Hold Square while it is UP, Circle while DOWN.");
            telemetry.addData("Mirror", cal.mirrorValidated ? "VALIDATED" : "not validated (BLUE needs its own teaching)");
            HiveTagMap.Cell c = t.observedCell;
            boolean blue = c == HiveTagMap.Cell.BLUE_FAR || c == HiveTagMap.Cell.BLUE_AUDIENCE;
            double tilt = c == null ? Double.NaN : targeting.lastTiltDeg(c);
            boolean up = gamepad1.x && !gamepad1.back, down = gamepad1.b && !gamepad1.back;
            if ((up || down) && blue && Double.isFinite(tilt) && t.source == HiveTargeting.Source.CAMERA) { tiltSum += tilt; tiltN++; }
            if (!up && !down && tiltN > 0) {
                if (tiltN < 30) msg = "Only " + tiltN + " frames: hold longer";
                else {
                    double mean = tiltSum / tiltN;
                    if (was[13]) blueUp[c.ordinal()] = mean; else blueDown[c.ordinal()] = mean;
                    String why = VisionValidation.mirrorCheck(cal, c, blueUp[c.ordinal()], blueDown[c.ordinal()]);
                    if (why.isEmpty()) { cal.mirrorValidated = true; msg = "MIRROR VALIDATED on " + c + ". Options saves."; }
                    else msg = why;
                }
                tiltSum = 0; tiltN = 0;
            }
            if (up || down) was[13] = up;
            if (c != null) telemetry.addData("Seen", "%s tilt %s (BLUE up %s / down %s)", c, fmt(tilt), fmt(blueUp[c.ordinal()]), fmt(blueDown[c.ordinal()]));
            if (press(14, gamepad1.a && gamepad1.back)) { cal.mirrorValidated = false; msg = "mirror OFF"; }
        } else if (valMode == 1) {
            telemetry.addLine("Hold still with a FULL cluster (4 tags) in view at several distances/angles. Cross accepts.");
            if (turret.lastFrameNew()) {
                List<TagObservation> f = turret.lastFrame();
                List<double[]> y = turret.lastYpr();
                for (HiveTagMap.Cell cell : HiveTagMap.Cell.values()) {
                    List<double[]> pos = new ArrayList<double[]>(), ypr = new ArrayList<double[]>();
                    for (int i = 0; i < f.size() && i < y.size(); i++) {
                        TagObservation o = f.get(i);
                        if (HiveTagMap.cellOf(o.id) != cell || !o.has3d() || !Double.isFinite(y.get(i)[0])) continue;
                        pos.add(new double[]{o.xIn, o.yIn, o.zIn}); ypr.add(y.get(i));
                    }
                    if (pos.size() >= 4) axisFinder.add(pos, ypr);
                }
            }
            int b = axisFinder.bestIndex();
            telemetry.addData("Frames", axisFinder.frames());
            telemetry.addData("Best axis", "%s, %s deg mean error", VisionValidation.AXES[b], fmt(axisFinder.meanErrorDeg(b)));
            telemetry.addData("Current", cal.singleTagNormalValidated ? "VALIDATED axis " + cal.tagNormalAxis : "off");
            if (press(14, gamepad1.a && !gamepad1.back)) {
                String axis = axisFinder.accepted(60, 4.0);
                if (axis.isEmpty()) msg = "Not accepted: need 60 full-cluster frames and under 4 deg error";
                else { cal.tagNormalAxis = axis; cal.singleTagNormalValidated = true; msg = "Single-tag normal VALIDATED (" + axis + "). Options saves."; }
            }
            if (press(15, gamepad1.a && gamepad1.back)) { cal.singleTagNormalValidated = false; axisFinder = new VisionValidation.NormalAxisFinder(); msg = "single-tag normal OFF, data cleared"; }
        } else {
            telemetry.addLine("A still tag in view. HOLD Cross: the turret sweeps ~+-15 deg. Triangle saves the result.");
            latency.turret(now, aim.turretDeg);
            if (sweeping && turret.lastFrameNew() && !turret.lastFrame().isEmpty()) {
                TagObservation o = turret.lastFrame().get(0);
                if (o.has3d()) {
                    double[] d = cal.camera.cameraDirToTurret(o.xIn, o.yIn, o.zIn);
                    latency.camera(turret.lastCaptureSec(), Math.toDegrees(Math.atan2(d[1], d[0])));
                }
            }
            double extra = latency.bestExtraSec(-0.05, 0.15, 0.002);
            double cur = Double.isFinite(cal.extraLatencySec) ? cal.extraLatencySec : 0;
            telemetry.addData("Samples", "%d frames, turret span %.0f deg", latency.samples(), latency.turretSpanDeg());
            telemetry.addData("Extra latency", Double.isFinite(extra) ? String.format(Locale.US, "%+.0f ms on top of the current %.0f ms", extra * 1000, cur * 1000) : "need more sweep data");
            if (press(16, gamepad1.y) && Double.isFinite(extra)) {
                cal.extraLatencySec = Math.max(0, cur + extra);
                latency = new VisionValidation.LatencyFinder();
                msg = String.format(Locale.US, "extra latency = %.0f ms. Options saves; sweep again to check it is ~0.", cal.extraLatencySec * 1000);
            }
        }
    }

    private static double[] nan4() { return new double[]{Double.NaN, Double.NaN, Double.NaN, Double.NaN}; }

    private static String fmt(double v) { return Double.isFinite(v) ? String.format(Locale.US, "%.2f", v) : "-"; }

    private boolean press(int i, boolean now) { boolean p = now && !was[i]; was[i] = now; return p; }
}
