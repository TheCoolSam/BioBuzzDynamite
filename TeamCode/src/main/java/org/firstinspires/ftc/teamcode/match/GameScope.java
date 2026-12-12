package org.firstinspires.ftc.teamcode.match;

/**
 * What the robot plays this event. ONE place to change it.
 *
 * <p>Dec 2026: POLLEN ONLY and NO shooting while moving.
 * <ul>
 *   <li>Every ball the robot holds is treated as POLLEN: the colour sensor only says "ball here / no ball", the
 *       autos always preload pollen, and the setup screens only ask for pollen.</li>
 *   <li>Moving shots stay OFF in every OpMode, even if an old settings file says ON. The robot shoots standing
 *       still (or nearly still), exactly like at the Dec 5 event.</li>
 * </ul>
 * To go back to pollen + nectar, set {@link #POLLEN_ONLY} to false and rebuild.
 */
public final class GameScope {
    private GameScope() { }

    /** true = the robot only ever handles POLLEN. */
    public static final boolean POLLEN_ONLY = true;

    /** false = never shoot while moving (no lead, no moving-shot gate), whatever the saved settings say. */
    public static final boolean MOVING_SHOTS_ALLOWED = false;
}
