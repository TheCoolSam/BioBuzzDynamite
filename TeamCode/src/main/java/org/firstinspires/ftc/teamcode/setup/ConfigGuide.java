package org.firstinspires.ftc.teamcode.setup;

import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.turret.TurretSetup;

/**
 * The robot configuration, in one list: every name the code looks for, the TYPE to pick on the Driver Hub, and the
 * port it is plugged into on our robot. "Setup 1: Robot Self-Check" (Cross) checks each line and says what to fix;
 * doc/START_HERE.md has the same table with pictures-in-words of the Driver Hub menus.
 *
 * <p>Names are case-sensitive: "frontLeft" is not "FrontLeft".
 */
public final class ConfigGuide {
    private ConfigGuide() { }

    public enum Kind { MOTOR, SERVO, CR_SERVO, ANALOG, COLOR_SENSOR, PINPOINT, LIMELIGHT }

    public static final class Entry {
        public final String name, typeOnHub, where, job;
        public final Kind kind;
        public final boolean required;

        Entry(String name, Kind kind, String typeOnHub, String where, String job, boolean required) {
            this.name = name; this.kind = kind; this.typeOnHub = typeOnHub; this.where = where; this.job = job; this.required = required;
        }
    }

    public static final Entry[] ALL = {
            new Entry(PedroConstants.FRONT_LEFT_MOTOR, Kind.MOTOR, "Motor (goBILDA 5202/3/4)", "Control Hub, Motor port 3", "drive", true),
            new Entry(PedroConstants.BACK_LEFT_MOTOR, Kind.MOTOR, "Motor (goBILDA 5202/3/4)", "Control Hub, Motor port 2", "drive", true),
            new Entry(PedroConstants.FRONT_RIGHT_MOTOR, Kind.MOTOR, "Motor (goBILDA 5202/3/4)", "Expansion Hub, Motor port 0", "drive", true),
            new Entry(PedroConstants.BACK_RIGHT_MOTOR, Kind.MOTOR, "Motor (goBILDA 5202/3/4)", "Expansion Hub, Motor port 1", "drive", true),
            new Entry("flywheel", Kind.MOTOR, "Motor (goBILDA 5202/3/4)", "Control Hub, Motor port 0", "shooter wheel", true),
            new Entry("intake", Kind.MOTOR, "Motor (goBILDA 5202/3/4)", "Control Hub, Motor port 1", "intake", true),
            new Entry("transfer", Kind.MOTOR, "Motor (goBILDA 5202/3/4)", "Expansion Hub, Motor port 2", "moves balls up to the shooter", true),
            new Entry("hood", Kind.SERVO, "Servo", "Control Hub, Servo port 0", "shot angle", true),
            new Entry("compression", Kind.SERVO, "Servo", "Control Hub, Servo port 1", "squeezes the ball for the shot", true),
            new Entry("pinion", Kind.CR_SERVO, "Continuous Rotation Servo  (NOT 'Servo'!)", "Control Hub, Servo port 5",
                    "turret Axon. The Axon itself must also be programmed to CR mode", true),
            new Entry(TurretSetup.HEXBORE, Kind.ANALOG, "Analog Input", "the Analog port the HexBore encoder is plugged into",
                    "turret angle. If it reads a fixed number while you turn the turret, try the other number of that port", true),
            new Entry(BallColorSensor.NAME, Kind.COLOR_SENSOR, "REV Color Sensor V3", "Control Hub, I2C Bus 3", "sees a ball at the ramp", true),
            new Entry(PedroConstants.PINPOINT_NAME, Kind.PINPOINT, "goBILDA Pinpoint Odometry Computer", "Expansion Hub, the I2C bus it is plugged into",
                    "robot position", true),
            new Entry("limelight", Kind.LIMELIGHT, "Limelight3A (it appears after you press Scan)", "the Control Hub USB port", "camera, finds the HIVE", true),
    };

    /** The one-line fix for a missing name. */
    public static String fix(Entry e) {
        return "ADD it: type '" + e.typeOnHub + "', name '" + e.name + "', on " + e.where + ".";
    }
}
