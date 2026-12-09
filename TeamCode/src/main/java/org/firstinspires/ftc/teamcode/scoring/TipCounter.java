package org.firstinspires.ftc.teamcode.scoring;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.vision.hive.HiveState;

import java.util.Locale;

/**
 * Rough "how close is the next tip" for the driver (Worlds W02). Pure logic, telemetry only: it never fires, blocks or
 * changes a shot.
 *
 * <p>It adds up OUR releases (with release evidence) since the last HIVE tip the camera saw, weighting a NECTAR as
 * {@link Config#nectarWeight} POLLEN. From the game manual: an empty CELL tips at 8 POLLEN (7 does not), and the
 * starting 3 NECTAR + 3 POLLEN tips it, so a NECTAR weighs about 5/3 POLLEN.
 *
 * <p>What it cannot know, and says so: a release is not a score (misses count too), our partner's shots are not
 * counted, and it does not know what the CELL held when counting started. A fresh, known HIVE state that differs from
 * the last one seen means a tip happened, and the count starts again from an empty CELL.
 */
public final class TipCounter {
    public static final class Config {
        public double nectarWeight = 5.0 / 3.0;
        /** POLLEN-equivalent weight at which an empty CELL tips (8 tips, 7 does not). */
        public double tipAt = 8.0;
    }

    private final Config c;
    private int pollen, nectar, tipsSeen;
    private HiveState lastKnown = HiveState.UNKNOWN;
    private String since = "START";

    public TipCounter(Config c) { this.c = c; }

    /** Start again (TeleOp START, or a driver reset). */
    public void reset(String why) { pollen = 0; nectar = 0; since = why; }

    /** A release WITH evidence of this ball type (null = unknown type: counted as POLLEN, the lighter guess). */
    public void released(BallType t) {
        if (t == BallType.NECTAR) nectar++;
        else pollen++;
    }

    /**
     * The HIVE state the targeting reports. Only a FRESH, KNOWN state counts. A change from one known state to the
     * other is a tip we saw.
     *
     * @return true when this call saw a tip
     */
    public boolean hive(HiveState s, boolean fresh) {
        if (s == null || !s.known() || !fresh) return false;
        boolean tipped = lastKnown.known() && s != lastKnown;
        lastKnown = s;
        if (tipped) { tipsSeen++; reset("the last tip seen"); }
        return tipped;
    }

    public double weight() { return pollen + c.nectarWeight * nectar; }

    public int tipsSeen() { return tipsSeen; }

    /** POLLEN still needed to tip, if the CELL was empty when counting started (0 = should already have tipped). */
    public int pollenToTip() { return (int) Math.max(0, Math.ceil(c.tipAt - weight() - 1e-9)); }

    public String describe() {
        int need = pollenToTip();
        return String.format(Locale.US, "we released %d POLLEN + %d NECTAR since %s | ~%d more POLLEN to tip if it was empty (partner shots and misses not known)",
                pollen, nectar, since, need);
    }
}
