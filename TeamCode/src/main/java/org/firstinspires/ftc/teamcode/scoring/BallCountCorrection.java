package org.firstinspires.ftc.teamcode.scoring;

/**
 * A driver's "I count N balls in the robot" correction, shared by driver 1 (Options + D-pad, one-driver play) and
 * driver 2 (Options + D-pad). Unchanged from driver 2's original behaviour: the first press on an UNKNOWN count
 * confirms the lowest count the robot is sure of; after that each press is +1 / -1 (never below 0).
 */
public final class BallCountCorrection {
    private BallCountCorrection() { }

    public static void up(BallInventory inventory, String who) {
        inventory.setKnown(Math.max(0, inventory.min()) + (inventory.knownCount() >= 0 ? 1 : 0), who);
    }

    public static void down(BallInventory inventory, String who) {
        inventory.setKnown(Math.max(0, (inventory.knownCount() >= 0 ? inventory.knownCount() : inventory.min()) - 1), who);
    }
}
