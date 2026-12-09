package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;

/**
 * Hub bulk reads in one place. One bulk read returns every motor encoder, velocity and analog input of a hub in a
 * single command, instead of one command per value (each command costs a couple of milliseconds per loop).
 *
 * <ul>
 *   <li>{@link #auto}: the SDK refreshes the cache by itself when a value is read a second time. Safe anywhere,
 *       including LinearOpModes with many inner loops. Used by the autos and every setup / tuning OpMode.</li>
 *   <li>{@link #manual}: exactly one bulk read per loop, even when the same value is read several times (the
 *       flywheel speed, for one, is read more than once a loop). Only for an iterative OpMode that calls
 *       {@link HubBulkCache#beginLoop()} at the top of EVERY init_loop / start / loop: BIOBUZZ Match.</li>
 * </ul>
 * Motor current and I2C devices (Pinpoint, colour sensors, Limelight) are never in the bulk read.
 */
public final class BulkReads {
    private BulkReads() { }

    /** AUTO bulk caching on every hub. Never throws. */
    public static void auto(HardwareMap map) {
        try {
            for (LynxModule hub : map.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        } catch (RuntimeException ignored) { }
    }

    /** MANUAL bulk caching on every hub; null (and AUTO where possible) if there is no hub. Never throws. */
    public static HubBulkCache manual(HardwareMap map) {
        try {
            List<HubBulkCache.Hub> hubs = new ArrayList<HubBulkCache.Hub>();
            for (LynxModule module : map.getAll(LynxModule.class)) {
                final LynxModule hub = module;
                hubs.add(new HubBulkCache.Hub() {
                    @Override public void setManual() { hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL); }
                    @Override public void clear() { hub.clearBulkCache(); }
                });
            }
            if (hubs.isEmpty()) return null;
            HubBulkCache c = new HubBulkCache(hubs);
            c.enableManual();
            c.beginLoop();
            return c;
        } catch (RuntimeException e) {
            auto(map);
            return null;
        }
    }
}
