package org.firstinspires.ftc.teamcode.setup;

import org.firstinspires.ftc.teamcode.auto.SimpleAutoStorage;

import java.util.Map;

/** The wheel and roller directions saved by Simple Auto (OPTIONS in INIT), so they are only set up once. */
public final class DriveDirections {
    /** FL, BL, FR, BR: true = reversed. Defaults are the usual mecanum (left side reversed). */
    public static boolean[] reversed() {
        Map<String, String> s = SimpleAutoStorage.load();
        return new boolean[]{flag(s, "REVERSE_FRONT_LEFT", true), flag(s, "REVERSE_BACK_LEFT", true),
                flag(s, "REVERSE_FRONT_RIGHT", false), flag(s, "REVERSE_BACK_RIGHT", false)};
    }

    public static boolean intakeReversed() { return flag(SimpleAutoStorage.load(), "REVERSE_INTAKE", false); }
    public static boolean transferReversed() { return flag(SimpleAutoStorage.load(), "REVERSE_TRANSFER", false); }

    private static boolean flag(Map<String, String> s, String key, boolean fallback) {
        String v = s.get(key);
        return v == null ? fallback : Boolean.parseBoolean(v);
    }

    private DriveDirections() { }
}
