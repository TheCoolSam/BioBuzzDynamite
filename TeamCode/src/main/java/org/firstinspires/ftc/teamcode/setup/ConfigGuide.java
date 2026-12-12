package org.firstinspires.ftc.teamcode.setup;

import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.turret.TurretSetup;

/**
 * The robot configuration, in one list: every name the code looks for, the TYPE to pick on the Driver Hub, and the
 * port it goes on (the wiring changed in Dec 2026: use the port each cable is really in; Self-Check finds mistakes). "Setup 1: Robot Self-Check" (Cross) checks each line and says what to fix;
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
            new Entry(PedroConstants.FRONT_LEFT_MOTOR, Kind.MOTOR, "Motor (goBILDA 5202/3/4)", "any Motor port (front left wheel)", "drive", true),
            new Entry(PedroConstants.BACK_LEFT_MOTOR, Kind.MOTOR, "Motor (goBILDA 5202/3/4)", "any Motor port (back left wheel)", "drive", true),
            new Entry(PedroConstants.FRONT_RIGHT_MOTOR, Kind.MOTOR, "Motor (goBILDA 5202/3/4)", "any Motor port (front right wheel)", "drive", true),
            new Entry(PedroConstants.BACK_RIGHT_MOTOR, Kind.MOTOR, "Motor (goBILDA 5202/3/4)", "any Motor port (back right wheel)", "drive", true),
            new Entry("flywheel", Kind.MOTOR, "Motor (goBILDA 5202/3/4)", "the Motor port the flywheel motor is in", "shooter wheel", true),
            new Entry("intake", Kind.MOTOR, "Motor (goBILDA 5202/3/4)", "the Motor port the intake motor is in", "intake", true),
            new Entry("transfer", Kind.MOTOR, "Motor (goBILDA 5202/3/4)", "the Motor port the transfer motor is in", "moves balls up to the shooter", true),
            new Entry("hood", Kind.SERVO, "Servo", "the Servo port the hood servo is in", "shot angle", true),
            new Entry("compression", Kind.SERVO, "Servo", "the Servo port the compression servo is in", "squeezes the ball for the shot", true),
            new Entry("pinion", Kind.CR_SERVO, "Continuous Rotation Servo  (NOT 'Servo'!)", "the Servo port the turret Axon is in",
                    "turret Axon. The Axon itself must also be programmed to CR mode", true),
            new Entry(TurretSetup.HEXBORE, Kind.ANALOG, "Analog Input", "the Analog port the HexBore encoder is plugged into",
                    "turret angle. If it reads a fixed number while you turn the turret, try the other number of that port", true),
            new Entry(BallColorSensor.NAME, Kind.COLOR_SENSOR, "REV Color Sensor V3", "the I2C bus the colour sensor is in", "sees a ball at the ramp", true),
            new Entry(PedroConstants.PINPOINT_NAME, Kind.PINPOINT, "goBILDA Pinpoint Odometry Computer", "the I2C bus the Pinpoint is in",
                    "robot position", true),
            new Entry("limelight", Kind.LIMELIGHT, "Limelight3A (it appears after you press Scan)", "the Control Hub USB port", "camera, finds the HIVE", true),
    };

    /** The one-line fix for a missing name. */
    public static String fix(Entry e) {
        return "ADD it: type '" + e.typeOnHub + "', name '" + e.name + "', on " + e.where + ".";
    }
}
