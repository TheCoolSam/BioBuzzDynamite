package org.firstinspires.ftc.teamcode.scoring;

import java.util.Locale;

/**
 * Slow inward "hold" on the intake so balls inside do not roll back out. Pure logic. OFF by default.
 *
 * <p>It only runs while ALL of these hold: the setting is on; nothing else is driving the intake (the ball path
 * owns it while collecting, shooting or ejecting); not ejecting (L2); not shooting; not e-stopped; and the count is
 * KNOWN, at least 1 and BELOW the robot's limit (G407: 4). At the limit or with an unknown count it never pulls in,
 * so it cannot grab an extra piece off the floor: the motor's brake (already on) holds the balls instead.
 */
public final class BallRetention {
    public static final class Config {
        public boolean enabled = false;
        public double holdPower = 0.15;
        public int limit = 4;

        public String toText() { return String.format(Locale.US, "hold.enabled=%b\nhold.power=%s\nhold.limit=%d\n", enabled, holdPower, limit); }

        public static Config fromText(String text) {
            Config c = new Config();
            if (text == null) return c;
            for (String line : text.split("\n")) {
                int eq = line.indexOf('=');
                if (eq < 0) continue;
                String k = line.substring(0, eq).trim(), v = line.substring(eq + 1).trim();
                try {
                    if (k.equals("hold.enabled")) c.enabled = Boolean.parseBoolean(v);
                    else if (k.equals("hold.power")) c.holdPower = Math.max(0, Math.min(0.3, Double.parseDouble(v)));
                    else if (k.equals("hold.limit")) c.limit = Math.max(1, Integer.parseInt(v));
                } catch (RuntimeException ignored) { }
            }
            return c;
        }
    }

    private final Config c;
    private String why = "off";

    public BallRetention(Config c) { this.c = c; }

    public Config config() { return c; }

    /**
     * @param sequencerIntake what the ball path asks of the intake (-1..1); anything non-zero wins
     * @param knownCount the robot's count, -1 if not known exactly
     * @return the intake command (-1..1, + = inward)
     */
    public double intake(double sequencerIntake, boolean eject, boolean shooting, boolean estop, int knownCount) {
        if (estop) { why = "e-stop"; return 0; }
        if (sequencerIntake != 0 || eject) { why = "ball path"; return eject && sequencerIntake == 0 ? 0 : sequencerIntake; }
        if (!c.enabled) { why = "off"; return 0; }
        if (shooting) { why = "shooting"; return 0; }
        if (knownCount < 0) { why = "count unknown: brake only"; return 0; }
        if (knownCount < 1) { why = "empty"; return 0; }
        if (knownCount >= c.limit) { why = "at the " + c.limit + "-ball limit: brake only"; return 0; }
        why = String.format(Locale.US, "holding %d at %.0f %%", knownCount, c.holdPower * 100);
        return Math.max(0, Math.min(0.3, c.holdPower));
    }

    public String why() { return why; }
}
