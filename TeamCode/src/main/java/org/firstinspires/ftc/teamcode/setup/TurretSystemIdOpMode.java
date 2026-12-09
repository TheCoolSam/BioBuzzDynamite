package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.ProfileComparison;
import org.firstinspires.ftc.teamcode.turret.CrTurretController;
import org.firstinspires.ftc.teamcode.turret.TurretSetup;
import org.firstinspires.ftc.teamcode.turret.TurretSystemId;
import org.firstinspires.ftc.teamcode.turret.feedback.TurretMeasurement;
import org.firstinspires.ftc.teamcode.vision.hive.HiveCalibration;

import java.util.ArrayList;
import java.util.List;

/**
 * Setup 4c: Turret AutoTune (Phase 3 R10). Needs a finished Setup 4b (feedback, direction, neutral, MEASURED limits).
 *
 * <p>Robot on blocks or the floor with nothing near the turret. Gamepad 1:
 * <ol>
 *   <li>INIT: read the safe range shown; it is the measured limits minus margins. Turret on its centre mark if the
 *       backend needs it (Triangle confirms). START.</li>
 *   <li>Hold Cross to RUN the measurement (releasing pauses it with the turret unpowered). It moves only inside the
 *       window, at low power for repositioning and short steps for speed. Circle = EMERGENCY STOP at any time.</li>
 *   <li>When it says MEASURED, hold Square to run the validation trials: 10 steps with the CURRENT gains, then 10
 *       with the CANDIDATE built from the measurement.</li>
 *   <li>The comparison shows both. Options saves the candidate ONLY if it is not worse on any measure (ACCEPT) - the
 *       old file stays as last known good in Dynamite AutoTune.</li>
 * </ol>
 * Numbers shown are what this turret did here; targets (1 deg stationary error, 0.5 deg repeatability) are goals.
 */
@TeleOp(name = "Setup 4c: Turret AutoTune (system ID)", group = "Setup")
public final class TurretSystemIdOpMode extends HostedOpMode {
    private final boolean[] was = new boolean[8];

    @Override
    public void runOpMode() {
        org.firstinspires.ftc.teamcode.robot.BulkReads.auto(hardwareMap);   // one bulk read per hub, refreshed automatically
        TurretSetup setup = MatchSettings.turretSetup();
        HiveCalibration hive = MatchSettings.hive();
        List<String> missing = new ArrayList<String>();
        TurretSystem turret = new TurretSystem(hardwareMap, setup, hive, missing);
        CrTurretController.Config baseline = setup.effectiveControl();
        String refuse = "";
        if (!setup.continuous()) refuse = "turret is POSITIONAL: system ID is for the CR turret";
        else if (!setup.usable()) refuse = "Setup 4b not finished: " + setup.problems();
        else if (!setup.limitsVerified) refuse = "limits not measured in Setup 4b: no safe window";
        TurretSystemId id = null;
        if (refuse.isEmpty()) {
            try { id = new TurretSystemId(new TurretSystemId.Config(), baseline); } catch (IllegalArgumentException e) { refuse = e.getMessage(); }
        }
        String msg = "";
        while (!started() && !stopped()) {
            turret.initLoop(getRuntime());
            if (press(0, g1().y)) msg = turret.confirmCentre(getRuntime());
            telemetry.addLine("Setup 4c: Turret AutoTune. Nothing near the turret. START, then HOLD Cross to measure.");
            telemetry.addData("Safe window", "%.0f .. %.0f deg (limits minus margins)", baseline.softMinDeg + 10, baseline.softMaxDeg - 10);
            if (!refuse.isEmpty()) telemetry.addData("CANNOT RUN", refuse);
            if (turret.needsCentreConfirm()) telemetry.addLine("Turret on its centre mark, then Triangle.");
            if (!missing.isEmpty()) telemetry.addData("Missing", missing);
            if (!msg.isEmpty()) telemetry.addData("Turret", msg);
            telemetry.update();
        }
        boolean estop = false;
        TurretSystemId.Validation vBase = null, vCand = null;
        CrTurretController.Config cand = null;
        ProfileComparison.Result cmp = null;
        double prev = getRuntime();
        while (active()) {
            double now = getRuntime(), dt = Math.max(0.001, now - prev);
            prev = now;
            if (g1().b && !estop) { estop = true; turret.emergencyStop(); if (id != null) id.abort("operator stop"); }
            TurretMeasurement m = turret.measure(now);
            double power = Double.NaN;
            if (estop || id == null) power = Double.NaN;
            else if (id.phase() != TurretSystemId.Phase.DONE && id.phase() != TurretSystemId.Phase.ABORTED) {
                if (g1().a) power = id.update(m, now, dt);   // released = paused, unpowered
            } else if (id.phase() == TurretSystemId.Phase.DONE && id.result().usable()) {
                if (cand == null) { cand = id.candidate(); vBase = new TurretSystemId.Validation(new TurretSystemId.Config(), baseline); vCand = new TurretSystemId.Validation(new TurretSystemId.Config(), cand); }
                if (g1().x) {
                    if (!vBase.done()) power = vBase.update(m, now, dt);
                    else if (!vCand.done()) power = vCand.update(m, now, dt);
                }
                if (vBase.done() && vCand.done() && cmp == null) cmp = new ProfileComparison().compare(vBase.trials, vCand.trials);
                if (press(1, g1().options) && cmp != null) {
                    if (cmp.verdict != ProfileComparison.Verdict.ACCEPT) msg = "NOT SAVED: candidate is " + cmp.verdict + " " + cmp.reasons;
                    else {
                        apply(setup.control, cand);
                        msg = BringUpStorage.write(TurretSetup.FILE, setup.toText()) ? "SAVED candidate gains. Restart OpModes. Old file kept (Dynamite AutoTune rollback)."
                                : "SAVE FAILED: " + BringUpStorage.lastError();
                    }
                }
            }
            turret.applyRaw(power);

            telemetry.addData("Turret", "%s", m.describe());
            if (!refuse.isEmpty()) telemetry.addData("CANNOT RUN", refuse);
            if (estop) telemetry.addLine("EMERGENCY STOP: restart the OpMode to run again.");
            if (id != null) {
                telemetry.addData("Phase", "%s: %s", id.phase(), id.status());
                if (id.phase() == TurretSystemId.Phase.DONE) telemetry.addData("Measured", id.result().describe());
            }
            if (vBase != null) telemetry.addData("Validation", "current %d/%d, candidate %d/%d (hold Square)", vBase.trials.size(), new TurretSystemId.Config().validationTrials,
                    vCand.trials.size(), new TurretSystemId.Config().validationTrials);
            if (cmp != null) {
                telemetry.addData("Current", cmp.baseline.describe());
                telemetry.addData("Candidate", cmp.candidate.describe());
                telemetry.addData("Verdict", "%s %s %s", cmp.verdict, cmp.reasons, cmp.verdict == ProfileComparison.Verdict.ACCEPT ? "(Options saves)" : "");
            }
            if (!msg.isEmpty()) telemetry.addData("Result", msg);
            telemetry.addLine("Hold Cross = measure, hold Square = validate, Circle = STOP");
            telemetry.update();
        }
        turret.stop();
    }

    /** Copy only the measured fields into the saved controller (limits and P/D stay as Setup 4b set them). */
    static void apply(CrTurretController.Config to, CrTurretController.Config from) {
        to.kS = from.kS; to.kSLeft = from.kSLeft; to.kSRight = from.kSRight; to.kV = from.kV; to.kA = from.kA;
        to.maxVelDegPerSec = from.maxVelDegPerSec; to.maxAccelDegPerSec2 = from.maxAccelDegPerSec2; to.brakeDegPerSec2 = from.brakeDegPerSec2;
    }

    private boolean press(int i, boolean b) { boolean p = b && !was[i]; was[i] = b; return p; }
}
