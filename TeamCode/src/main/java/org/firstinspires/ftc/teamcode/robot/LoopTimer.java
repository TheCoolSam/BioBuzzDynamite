package org.firstinspires.ftc.teamcode.robot;

import java.util.Locale;

/** Loop time for the screen: smoothed average and a slowly decaying worst case. Pure logic, seconds in. */
public final class LoopTimer {
    private double last = Double.NaN, avg = Double.NaN, worst;

    /** Call once per loop with the current time in seconds. */
    public void tick(double nowSec) {
        if (Double.isFinite(last) && nowSec > last) {
            double dt = Math.min(1.0, nowSec - last);
            avg = Double.isNaN(avg) ? dt : avg + 0.05 * (dt - avg);
            worst = Math.max(worst * 0.995, dt);
        }
        last = nowSec;
    }

    public double averageMs() { return Double.isNaN(avg) ? Double.NaN : avg * 1000; }

    public double worstMs() { return worst * 1000; }

    /** Ticks and describes, e.g. "18 ms avg (55 Hz), worst 41 ms". */
    public String tickAndDescribe(double nowSec) { tick(nowSec); return describe(); }

    public String describe() {
        if (Double.isNaN(avg)) return "measuring";
        return String.format(Locale.US, "%.0f ms avg (%.0f Hz), worst %.0f ms", avg * 1000, 1.0 / Math.max(1e-3, avg), worst * 1000);
    }
}
