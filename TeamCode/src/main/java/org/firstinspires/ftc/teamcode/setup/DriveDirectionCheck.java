package org.firstinspires.ftc.teamcode.setup;

import org.firstinspires.ftc.teamcode.pedro.PedroConstants;

import java.util.Map;

/**
 * Drive-wheel direction check (Tune: Everything step 2). Pure logic, no hardware: the OpMode spins one wheel at a
 * time with the saved direction and the driver answers what it did.
 * <ul>
 *   <li>FORWARD: the wheel rolled the robot forward (on blocks: the top of the wheel moved toward the robot's front).
 *       The saved direction is right.</li>
 *   <li>BACKWARD: the direction is flipped for that wheel.</li>
 *   <li>a DIFFERENT wheel moved: the configuration has that name on the wrong port. Directions are NOT saved until the
 *       configuration is fixed, because a direction saved for the wrong motor would be wrong everywhere.</li>
 * </ul>
 * The result is saved with {@link #putInto(Map)} under the same keys every drive user reads ({@link DriveDirections}:
 * BIOBUZZ Match, the autos, Pedro).
 */
public final class DriveDirectionCheck {
    /** Same order as {@link DriveDirections#reversed()}: FL, BL, FR, BR. */
    public static final String[] NAMES = {PedroConstants.FRONT_LEFT_MOTOR, PedroConstants.BACK_LEFT_MOTOR,
            PedroConstants.FRONT_RIGHT_MOTOR, PedroConstants.BACK_RIGHT_MOTOR};
    public static final String[] LABELS = {"FRONT LEFT", "BACK LEFT", "FRONT RIGHT", "BACK RIGHT"};
    public static final String[] KEYS = {"REVERSE_FRONT_LEFT", "REVERSE_BACK_LEFT", "REVERSE_FRONT_RIGHT", "REVERSE_BACK_RIGHT"};

    public enum Answer { FORWARD, BACKWARD }

    private final boolean[] start = new boolean[4], reversed = new boolean[4];
    private final boolean[] answered = new boolean[4];
    /** -1 = the right wheel moved; otherwise the index of the wheel that really moved. */
    private final int[] movedInstead = {-1, -1, -1, -1};
    private int current;

    public DriveDirectionCheck(boolean[] saved) {
        for (int i = 0; i < 4; i++) { start[i] = saved[i]; reversed[i] = saved[i]; }
    }

    /** The wheel being checked (0..3), or 4 when every wheel has an answer. */
    public int current() { return current; }

    public boolean finished() { return current >= 4; }

    /** Direction to spin wheel i with right now (true = REVERSE). */
    public boolean reversed(int i) { return reversed[i]; }

    public boolean[] reversed() { return reversed.clone(); }

    /** The wheel moved, the driver says which way. */
    public void answer(Answer a) {
        if (finished()) return;
        if (a == Answer.BACKWARD) reversed[current] = !reversed[current];
        movedInstead[current] = -1;
        answered[current] = true;
        current++;
    }

    /** A different wheel moved: which one really did (0..3). */
    public void otherWheel(int whichMoved) {
        if (finished() || whichMoved < 0 || whichMoved > 3) return;
        movedInstead[current] = whichMoved == current ? -1 : whichMoved;
        answered[current] = true;
        current++;
    }

    /** Start over from the first wheel, keeping the directions found so far. */
    public void restart() {
        current = 0;
        for (int i = 0; i < 4; i++) { answered[i] = false; movedInstead[i] = -1; }
    }

    /** Any name on the wrong port: fix the configuration before saving. */
    public boolean configSwapped() {
        for (int m : movedInstead) if (m >= 0) return true;
        return false;
    }

    /** One line per wrong port, saying which names to swap in the configuration; "" when none. */
    public String swapReport() {
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            int m = movedInstead[i];
            if (m < 0) continue;
            if (b.length() > 0) b.append(' ');
            b.append(String.format("'%s' spun the %s wheel: in Configure Robot swap the names '%s' and '%s'.",
                    NAMES[i], LABELS[m], NAMES[i], NAMES[m]));
        }
        return b.toString();
    }

    /** Wheels whose direction changed from the saved one. */
    public String changes() {
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < 4; i++) if (reversed[i] != start[i]) b.append(b.length() > 0 ? ", " : "").append(LABELS[i]);
        return b.length() == 0 ? "no change (all were right)" : "flipped " + b;
    }

    /** Ready to save: every wheel answered and no name on the wrong port. */
    public boolean canSave() {
        for (boolean a : answered) if (!a) return false;
        return !configSwapped();
    }

    /** Writes the directions under the keys every drive user reads; keeps every other saved value. */
    public Map<String, String> putInto(Map<String, String> all) {
        for (int i = 0; i < 4; i++) all.put(KEYS[i], Boolean.toString(reversed[i]));
        return all;
    }
}
