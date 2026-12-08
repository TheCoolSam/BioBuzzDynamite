package org.firstinspires.ftc.teamcode.robot;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Explicit fault domains (R04). Pure logic. Each domain is OK, DEGRADED (works with less) or FAULT (its mechanisms
 * are stopped). A domain's fault only invalidates what DEPENDS on it; driving is its own domain and never depends on
 * the launcher, turret or vision. A FAULT is latched: it clears only through {@link #recover} (an explicit operator
 * or code path that re-checked the hardware), never silently because the symptom went away.
 *
 * <pre>
 *   DRIVE         -> nothing else depends on it (manual driving must survive every other fault)
 *   LOCALIZATION  -> moving shots, HIVE memory between frames, chassis assist, Pedro auto
 *   TURRET        -> automatic aim and automatic shots (manual turret / held straight may still work)
 *   VISION        -> automatic shots (manual shots still allowed)
 *   FLYWHEEL      -> every shot
 *   BALL_PATH     -> every shot and collection
 *   HOOD_COMP     -> automatic shots (manual shots allowed with essential protection)
 * </pre>
 */
public final class FaultDomains {
    public enum Domain { DRIVE, LOCALIZATION, TURRET, VISION, FLYWHEEL, BALL_PATH, HOOD_COMP }

    public enum Level { OK, DEGRADED, FAULT }

    private final Level[] level = new Level[Domain.values().length];
    private final String[] why = new String[Domain.values().length];
    private final boolean[] latched = new boolean[Domain.values().length];

    public FaultDomains() {
        for (int i = 0; i < level.length; i++) { level[i] = Level.OK; why[i] = ""; }
    }

    /**
     * Report this loop's condition. DEGRADED/OK follow the report; FAULT latches until {@link #recover}.
     */
    public void report(Domain d, Level l, String reason) {
        int i = d.ordinal();
        if (latched[i] && l != Level.FAULT) return;   // stays FAULT until recovered explicitly
        level[i] = l;
        why[i] = l == Level.OK ? "" : reason == null ? "" : reason;
        if (l == Level.FAULT) latched[i] = true;
    }

    /** Explicit recovery after the cause was dealt with (e.g. e-stop release, re-reference, jam cleared by the driver). */
    public void recover(Domain d) { int i = d.ordinal(); latched[i] = false; level[i] = Level.OK; why[i] = ""; }

    public Level level(Domain d) { return level[d.ordinal()]; }

    public String why(Domain d) { return why[d.ordinal()]; }

    public boolean ok(Domain d) { return level[d.ordinal()] == Level.OK; }

    public boolean faulted(Domain d) { return level[d.ordinal()] == Level.FAULT; }

    /** Automatic (aimed) shots need every domain they depend on to be usable. Returns "" or the first reason. */
    public String autoShotBlocker() {
        for (Domain d : new Domain[]{Domain.BALL_PATH, Domain.FLYWHEEL, Domain.TURRET, Domain.VISION, Domain.HOOD_COMP})
            if (faulted(d)) return d + " fault: " + why(d);
        return "";
    }

    /** Manual shots: only the essential mechanisms. */
    public String manualShotBlocker() {
        for (Domain d : new Domain[]{Domain.BALL_PATH, Domain.FLYWHEEL}) if (faulted(d)) return d + " fault: " + why(d);
        return "";
    }

    /** Things that use the robot's field position (moving shots, memory, assist, Pedro). */
    public boolean localizationUsable() { return !faulted(Domain.LOCALIZATION); }

    /** READY / DEGRADED / UNSAFE summary line. */
    public String summary() {
        List<String> bad = new ArrayList<String>();
        boolean fault = false;
        for (Domain d : Domain.values()) {
            if (level[d.ordinal()] == Level.OK) continue;
            fault |= level[d.ordinal()] == Level.FAULT;
            bad.add(String.format(Locale.US, "%s %s%s", d, level[d.ordinal()], why[d.ordinal()].isEmpty() ? "" : " (" + why[d.ordinal()] + ")"));
        }
        if (bad.isEmpty()) return "all OK";
        return (faulted(Domain.DRIVE) ? "UNSAFE: " : fault ? "FAULT: " : "DEGRADED: ") + String.join("; ", bad);
    }
}
