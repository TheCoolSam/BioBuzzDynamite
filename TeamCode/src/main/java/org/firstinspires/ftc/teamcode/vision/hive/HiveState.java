package org.firstinspires.ftc.teamcode.vision.hive;

/**
 * Which CELL of OUR HIVE is up. The manual's two sides of a HIVE are its FAR CELL (away from the audience) and its
 * AUDIENCE CELL ({@link HiveTagMap}); "side A up" = FAR_UP, "side B up" = AUDIENCE_UP.
 */
public enum HiveState {
    FAR_UP, AUDIENCE_UP, TIPPING, UNKNOWN;

    public boolean known() { return this == FAR_UP || this == AUDIENCE_UP; }

    /** The upward (scoring) CELL of this alliance's HIVE, or null. */
    public HiveTagMap.Cell upCell(org.firstinspires.ftc.teamcode.match.AllianceColor a) {
        if (!known() || a == null) return null;
        boolean red = a == org.firstinspires.ftc.teamcode.match.AllianceColor.RED, blue = a == org.firstinspires.ftc.teamcode.match.AllianceColor.BLUE;
        if (!red && !blue) return null;
        if (this == FAR_UP) return red ? HiveTagMap.Cell.RED_FAR : HiveTagMap.Cell.BLUE_FAR;
        return red ? HiveTagMap.Cell.RED_AUDIENCE : HiveTagMap.Cell.BLUE_AUDIENCE;
    }

    /** The state in which this CELL is up. */
    public static HiveState withUp(HiveTagMap.Cell c) {
        return c == HiveTagMap.Cell.RED_FAR || c == HiveTagMap.Cell.BLUE_FAR ? FAR_UP : AUDIENCE_UP;
    }

    public static boolean isFar(HiveTagMap.Cell c) { return c == HiveTagMap.Cell.RED_FAR || c == HiveTagMap.Cell.BLUE_FAR; }
}
