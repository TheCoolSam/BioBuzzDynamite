package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.scoring.TouchpadCall;

/**
 * PS5 lightbar + rumble for the tuning steps, so the driver can watch the ball and not the Driver Station:
 * <ul>
 *   <li>GREEN = ready to fire. AMBER = not ready yet (flywheel, hood, no target). RED = stopped.</li>
 *   <li>BLUE + one buzz = fired, waiting for your call (click = made, swipe = the miss).</li>
 *   <li>WHITE flash + short buzz = call recorded. PURPLE + two buzzes = this step is done.</li>
 * </ul>
 * The colour is only sent when it changes (every send is a message to the controller).
 */
public final class PadSignals {
    public enum State { OFF, NOT_READY, READY, WAITING_CALL, RECORDED, DONE, STOPPED }

    private State last = null;
    private double flashUntil = -1;

    /** Set the state; RECORDED shows for 0.4 s and then goes back to whatever is set next. */
    public void show(Gamepad g, State s, double now) {
        if (g == null) return;
        if (now < flashUntil && s != State.STOPPED && s != State.DONE && s != State.WAITING_CALL) return;
        if (s == last) return;
        try {
            switch (s) {
                case NOT_READY: g.setLedColor(1, 0.45, 0, Gamepad.LED_DURATION_CONTINUOUS); break;
                case READY: g.setLedColor(0, 1, 0, Gamepad.LED_DURATION_CONTINUOUS); break;
                case WAITING_CALL: g.setLedColor(0, 0.3, 1, Gamepad.LED_DURATION_CONTINUOUS); g.rumble(250); break;
                case RECORDED: g.setLedColor(1, 1, 1, 400); g.rumble(120); flashUntil = now + 0.4; break;
                case DONE: g.setLedColor(0.7, 0, 1, Gamepad.LED_DURATION_CONTINUOUS); g.rumbleBlips(2); break;
                case STOPPED: g.setLedColor(1, 0, 0, Gamepad.LED_DURATION_CONTINUOUS); break;
                default: g.setLedColor(0, 0, 0.15, Gamepad.LED_DURATION_CONTINUOUS);
            }
        } catch (RuntimeException ignored) { }
        last = s;
    }

    /** Feed the gamepad's touchpad into a call reader. */
    public static TouchpadCall.Call read(TouchpadCall calls, Gamepad g, double now) {
        if (g == null) return null;
        return calls.update(now, g.touchpad_finger_1, g.touchpad_finger_1_x, g.touchpad_finger_1_y, g.touchpad, g.touchpad_finger_2);
    }

    /** Touchpad signs saved by the Tune OpMode (or the defaults). */
    public static TouchpadCall.Config savedConfig() {
        TouchpadCall.Config c = new TouchpadCall.Config();
        TuneProgress p = TuneProgress.fromText(BringUpStorage.read(TuneProgress.FILE));
        c.xSign = p.padXSign;
        c.ySign = p.padYSign;
        return c;
    }
}
