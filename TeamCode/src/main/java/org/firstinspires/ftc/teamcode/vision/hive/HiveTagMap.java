package org.firstinspires.ftc.teamcode.vision.hive;

import org.firstinspires.ftc.teamcode.match.AllianceColor;

/**
 * BIOBUZZ AprilTag IDs, from the 2026-2027 Competition Manual section 9.9 (Fig 9-15 to 9-17):
 * 16 tags, 36h11, in four 4-tag clusters, one cluster on the bottom face of each CELL.
 * <pre>
 *   30-33  RED  CELL, far side (opposite the audience)
 *   34-37  RED  CELL, audience side
 *   38-41  BLUE CELL, audience side
 *   42-45  BLUE CELL, far side
 * </pre>
 * Each ALLIANCE launches only into its own HIVE (G426), and only the UPWARD CELL can earn a HIVE TIP (10.5.1).
 * Each HIVE has two CELLs and is bi-stable: when it tips, the two CELLs swap (up becomes down).
 */
public final class HiveTagMap {
    public enum Cell {
        RED_FAR(30, AllianceColor.RED), RED_AUDIENCE(34, AllianceColor.RED),
        BLUE_AUDIENCE(38, AllianceColor.BLUE), BLUE_FAR(42, AllianceColor.BLUE);

        public final int firstId;
        public final AllianceColor alliance;

        Cell(int firstId, AllianceColor alliance) { this.firstId = firstId; this.alliance = alliance; }

        /** The other CELL of the same HIVE. */
        public Cell partner() {
            switch (this) {
                case RED_FAR: return RED_AUDIENCE;
                case RED_AUDIENCE: return RED_FAR;
                case BLUE_AUDIENCE: return BLUE_FAR;
                default: return BLUE_AUDIENCE;
            }
        }
    }

    public static final int FIRST_ID = 30, LAST_ID = 45;

    private HiveTagMap() { }

    /** The CELL a tag belongs to, or null for any other ID (not a scoring target). */
    public static Cell cellOf(int id) {
        if (id < FIRST_ID || id > LAST_ID) return null;
        return Cell.values()[(id - FIRST_ID) / 4];
    }

    /** True if the tag marks a CELL this alliance may shoot at. UNKNOWN alliance accepts both (tuning only). */
    public static boolean ours(int id, AllianceColor alliance) {
        Cell c = cellOf(id);
        return c != null && (alliance == AllianceColor.UNKNOWN || alliance == null || c.alliance == alliance);
    }
}
