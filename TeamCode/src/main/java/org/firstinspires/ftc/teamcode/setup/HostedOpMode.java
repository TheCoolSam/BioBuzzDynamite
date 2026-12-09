package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * A setup OpMode that also runs as one step of "Tune: Everything". On its own (picked on the Driver Station) it is
 * exactly the OpMode it always was. Inside the Tune OpMode the host answers "started / still running / stop" and
 * passes its gamepads, so the step ends when the host moves on (step saved, or the driver skips) and the Driver
 * Station STOP still stops everything.
 *
 * <p>The setups call {@link #active()}, {@link #started()}, {@link #stopped()}, {@link #g1()} and {@link #g2()}
 * instead of the final LinearOpMode methods and fields.
 */
public abstract class HostedOpMode extends LinearOpMode {
    public interface Host {
        /** The driver started this step (in INIT of a step: false until they click the touchpad). */
        boolean stepStarted();
        /** The step may keep running (false: Driver Station STOP, the step is saved and done, or skipped). */
        boolean stepActive();
        boolean stepStopped();
        double runtime();
        Gamepad pad1();
        Gamepad pad2();
    }

    private Host host;

    /** Runs this step inside the host, on the host's thread. Returns when the step's runOpMode returns. */
    public final void runHosted(Host h, HardwareMap hw, Telemetry t) throws InterruptedException {
        host = h;
        hardwareMap = hw;
        telemetry = t;
        gamepad1 = h.pad1();
        gamepad2 = h.pad2();
        runOpMode();
    }

    public final boolean hosted() { return host != null; }

    protected final boolean active() { return host == null ? opModeIsActive() : host.stepActive(); }

    protected final boolean started() { return host == null ? isStarted() : host.stepStarted(); }

    protected final boolean stopped() { return host == null ? isStopRequested() : host.stepStopped(); }

    protected final Gamepad g1() { return host == null ? gamepad1 : host.pad1(); }

    protected final Gamepad g2() { return host == null ? gamepad2 : host.pad2(); }

    @Override public void waitForStart() {
        if (host == null) { super.waitForStart(); return; }
        while (!host.stepStarted() && !host.stepStopped()) { try { Thread.sleep(10); } catch (InterruptedException e) { Thread.currentThread().interrupt(); return; } }
    }

    @Override public double getRuntime() { return host == null ? super.getRuntime() : host.runtime(); }
}
