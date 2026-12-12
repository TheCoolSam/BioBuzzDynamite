package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;

import org.firstinspires.ftc.teamcode.turret.TurretSetup;
import org.firstinspires.ftc.teamcode.turret.feedback.AxonMultiTurnFeedback;
import org.firstinspires.ftc.teamcode.turret.feedback.PairedTurretAngle;
import org.firstinspires.ftc.teamcode.turret.feedback.PairingCalibrator;
import org.firstinspires.ftc.teamcode.turret.feedback.TurretMeasurement;

import java.util.Locale;

/**
 * Setup 4d: Turret Pairing. Pairs the turret Axon's 4th wire (2.5:1) with the AndyMark HexBore Absolute Encoder so the
 * match code knows the turret angle at power-up, with no centre mark. Needs Setup 4b done for the Axon CR backend.
 * Robot on blocks, turret free, cables free. Gamepad 1.
 *
 * <p>Robot configuration: the HexBore's ANALOG output on an analog port, as an "Analog Input" named
 * {@code turretAbsEncoder} (a different name from the Axon's wire).
 *
 * <p>L1/R1 change step. D-pad left/right jogs the turret slowly (never past the turret cap, 100 deg by default, counted by the Axon).
 * <b>Create = EMERGENCY STOP</b> (again to release). Options saves.
 * <ol>
 *   <li>CENTRE: turret on its centre mark by hand (power off), Cross.</li>
 *   <li>BAND: jog until the encoder reading has wrapped once, Cross.</li>
 *   <li>RATIO: Cross to start, jog at least 60 deg, Cross to save. D-pad up/down fine-tunes it (+-0.01) if you know
 *       the gear teeth.</li>
 *   <li>VERIFY: Cross clears, jog across the travel, Cross again to mark verified.</li>
 *   <li>SWITCH: hold Triangle 1 s to turn the pairing ON/OFF (ON only once verified). OFF = exactly today's behaviour.</li>
 * </ol>
 */
// Hidden from the Driver Hub list (Dec 2026, easier tuning): pairing is never on (HexBore only). Delete this line to show it again.
@com.qualcomm.robotcore.eventloop.opmode.Disabled
@TeleOp(name = "Setup 4d: Turret Pairing (Axon + HexBore)", group = "Setup")
public final class TurretPairingSetupOpMode extends LinearOpMode {
    private static final String[] STEPS = {"1 CENTRE", "2 BAND", "3 RATIO", "4 VERIFY", "5 SWITCH"};
    private static final double JOG_POWER = 0.2, CAP_DEG = 130;
    private final boolean[] was = new boolean[16];

    @Override
    public void runOpMode() {
        org.firstinspires.ftc.teamcode.robot.BulkReads.auto(hardwareMap);   // one bulk read per hub, refreshed automatically
        MatchSettings.load();   // applies the saved turret cap
        TurretSetup setup = TurretSetup.fromText(BringUpStorage.read(TurretSetup.FILE));
        CRServo cr = null;
        AnalogInput axonIn = null, encIn = null;
        try {
            cr = hardwareMap.get(CRServo.class, setup.servoName);
            cr.setDirection(setup.servoReversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            if (cr instanceof PwmControl) ((PwmControl) cr).setPwmRange(TurretSystem.AXON);
            cr.setPower(0);
        } catch (RuntimeException e) { cr = null; }
        try { axonIn = hardwareMap.get(AnalogInput.class, setup.axonFeedbackName); } catch (RuntimeException e) { axonIn = null; }
        try { encIn = hardwareMap.get(AnalogInput.class, setup.pairedEncoderName); } catch (RuntimeException e) { encIn = null; }

        PairedTurretAngle.Config pc = setup.pairedConfig();
        PairingCalibrator cal = new PairingCalibrator(pc);
        AxonMultiTurnFeedback axon = new AxonMultiTurnFeedback(setup.axon);
        String ready = setup.countsOnPairedEncoder() ? "NOT USED: the turret counts turns on the HexBore itself (Setup 4b). Nothing to pair."
                : setup.backend != TurretSetup.Backend.AXON_CR_ANALOG ? "Setup 4b backend must be \"Axon CR + 4th wire\""
                : !setup.axon.problems().isEmpty() ? "Setup 4b first: Axon " + setup.axon.problems().get(0)
                : !setup.directionVerified ? "Setup 4b first: direction" : "";

        while (!isStarted() && !isStopRequested()) {
            telemetry.addLine("Setup 4d: Turret pairing (Axon 2.5:1 + HexBore encoder). Robot on blocks, turret free.");
            telemetry.addData("Needs", ready.isEmpty() ? "nothing" : ready);
            telemetry.addData("Devices", "CR %s | Axon wire %s | encoder \"%s\" %s", cr != null ? "ok" : "MISSING", axonIn != null ? "ok" : "MISSING",
                    setup.pairedEncoderName, encIn != null ? "ok" : "MISSING (Analog Input)");
            telemetry.addData("Saved", pc.enabled ? (pc.verified ? "ON, verified" : "ON, NOT verified") : "OFF");
            telemetry.update();
        }
        if (cr instanceof PwmControl) ((PwmControl) cr).setPwmEnable();
        int step = 0;
        boolean estop = false;
        String msg = "";
        double holdSince = Double.NaN;
        while (opModeIsActive()) {
            double now = getRuntime();
            if (press(0, gamepad1.left_bumper)) { step = (step + STEPS.length - 1) % STEPS.length; msg = ""; }
            if (press(1, gamepad1.right_bumper)) { step = (step + 1) % STEPS.length; msg = ""; }
            if (press(2, gamepad1.back)) { estop = !estop; msg = estop ? "EMERGENCY STOP: Create again to release" : "released"; }
            if (press(3, gamepad1.options)) {
                setup.axonZeroShaftFraction = pc.axonZero;
                msg = BringUpStorage.write(TurretSetup.FILE, setup.toText()) ? "SAVED" : "SAVE FAILED: " + BringUpStorage.lastError();
            }
            double axonV = axonIn == null ? Double.NaN : volts(axonIn), encV = encIn == null ? Double.NaN : volts(encIn);
            TurretMeasurement m = axon.update(axonV, now);
            double counted = m.usable() ? m.angleDeg : Double.NaN;
            double axonFrac = axon.lastShaftFraction();
            cal.track(encV);

            telemetry.addLine("=== " + STEPS[step] + " ===  (L1/R1 step, D-pad L/R jog, Create E-STOP, Options save)");
            telemetry.addData("Readings", "Axon %.3f V | encoder %.3f V | turret (Axon count) %s", axonV, encV,
                    Double.isFinite(counted) ? String.format(Locale.US, "%+.1f deg", counted) : "unknown until CENTRE");
            telemetry.addData("Ratios", "Axon %.2f (80T/200T), encoder %.3f | closest wrong fit %.0f deg (needs %.0f+)",
                    pc.axonRatio, pc.encRatio, PairedTurretAngle.minSeparationDeg(pc.axonRatio, pc.encRatio, pc.searchSpanDeg()), (pc.uniqueFactor + 1) * pc.agreeDeg);
            if (!ready.isEmpty()) telemetry.addLine("NOT READY: " + ready);

            double power = 0;
            boolean canJog = ready.isEmpty() && Double.isFinite(counted) && !estop;
            double cap = org.firstinspires.ftc.teamcode.turret.TurretCap.limit(CAP_DEG);   // battery on the turret
            if (canJog && gamepad1.dpad_left && counted < cap) power = JOG_POWER;      // + = LEFT
            if (canJog && gamepad1.dpad_right && counted > -cap) power = -JOG_POWER;

            switch (step) {
                case 0:
                    telemetry.addLine("Power off the turret by hand onto its centre mark, hold still, press Cross.");
                    if (press(4, gamepad1.a)) {
                        String r = cal.centre(axonFrac, encV);
                        if (r.isEmpty() && axon.referenceAt(0)) { setup.axonZeroShaftFraction = pc.axonZero; msg = "centre recorded"; }
                        else msg = r.isEmpty() ? "no Axon reading yet" : r;
                    }
                    power = 0;
                    break;
                case 1:
                    cal.band(encV);
                    telemetry.addData("Band", "%s%s", cal.describeBand(), cal.bandComplete() ? ": Cross saves" : ": keep jogging (a wrap every 90 deg of turret at 4:1)");
                    if (press(5, gamepad1.a)) { String r = cal.saveBand(); msg = r.isEmpty() ? "band saved" : r; }
                    break;
                case 2:
                    telemetry.addData("Ratio", cal.ratioStatus(counted));
                    if (press(6, gamepad1.a)) {
                        String r = Double.isNaN(cal.ratioLive(counted)) ? cal.ratioStart(counted) : cal.ratioFinish(counted);
                        msg = r.isEmpty() ? (Double.isNaN(cal.ratioLive(counted)) ? "started: jog 60+ deg" : String.format(Locale.US, "ratio saved: %.3f, sign %+d", pc.encRatio, pc.encSign)) : r;
                    }
                    if (press(7, gamepad1.dpad_up)) { pc.encRatio += 0.01; pc.verified = false; }
                    if (press(8, gamepad1.dpad_down)) { pc.encRatio = Math.max(0.5, pc.encRatio - 0.01); pc.verified = false; }
                    break;
                case 3: {
                    PairedTurretAngle.Result r = cal.verify(counted, axonFrac, encV);
                    telemetry.addData("Pair says", r.describe());
                    telemetry.addData("Run", cal.verifyStatus());
                    String v = cal.verifyVerdict();
                    telemetry.addData("Verdict", v.isEmpty() ? "PASS: Cross marks verified" : v);
                    if (press(9, gamepad1.a)) {
                        if (v.isEmpty()) { cal.verifyFinish(); msg = "VERIFIED: Options to save"; }
                        else { cal.verifyReset(); msg = "cleared: jog across the travel"; }
                    }
                    break;
                }
                default: {
                    PairedTurretAngle.Result r = PairedTurretAngle.solve(pc, axonFrac, PairedTurretAngle.encoderFraction(pc, encV));
                    telemetry.addData("Pair says", r.describe());
                    telemetry.addData("Pairing", pc.enabled ? "ON" : "OFF (turret centre mark + Triangle at INIT, as before)");
                    if (gamepad1.y) {
                        if (Double.isNaN(holdSince)) holdSince = now;
                        if (now - holdSince > 1.0) {
                            holdSince = Double.POSITIVE_INFINITY;
                            if (!pc.enabled && !pc.verified) msg = "verify first (step 4)";
                            else { pc.enabled = !pc.enabled; msg = "pairing " + (pc.enabled ? "ON" : "OFF") + ": Options to save"; }
                        }
                    } else holdSince = Double.NaN;
                    break;
                }
            }
            if (cr != null) cr.setPower(estop ? 0 : power);
            if (estop) telemetry.addLine("*** EMERGENCY STOP: turret power off ***");
            if (!pc.problems().isEmpty()) telemetry.addData("Still needed", pc.problems().get(0));
            telemetry.addData("Turret cap", org.firstinspires.ftc.teamcode.turret.TurretCap.describe());
            if (!msg.isEmpty()) telemetry.addData("Last", msg);
            telemetry.update();
        }
        if (cr != null) cr.setPower(0);
    }

    private static double volts(AnalogInput a) {
        try { return a.getVoltage(); } catch (RuntimeException e) { return Double.NaN; }
    }

    private boolean press(int i, boolean now) { boolean p = now && !was[i]; was[i] = now; return p; }
}
