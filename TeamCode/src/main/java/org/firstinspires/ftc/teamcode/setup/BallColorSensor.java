package org.firstinspires.ftc.teamcode.setup;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.planning.pickup.BallType;
import org.firstinspires.ftc.teamcode.robot.RobotHardwareConfig;
import org.firstinspires.ftc.teamcode.scoring.BallColorClassifier;

/**
 * The REV Color Sensor V3 behind the ramp wall. Configure it in the Robot Configuration as
 * "REV Color Sensor V3" named {@value #NAME} on an I2C port.
 *
 * <p>Also the competition {@link RobotHardwareConfig.EntryClassifier}: {@link #classify()} answers for the
 * latest {@link #read()}.
 */
public final class BallColorSensor implements RobotHardwareConfig.EntryClassifier {
    public static final String NAME = "colorSensor";
    /** Sensor gain: higher reads dim balls better; the teach and the match must use the same value. */
    public static final float GAIN = 8f;

    private RevColorSensorV3 sensor;
    private final BallColorClassifier classifier;
    private BallColorClassifier.Sample last;

    /** classifier may be null (Teach mode, or not taught yet: everything reads unknown). */
    public BallColorSensor(BallColorClassifier classifier) { this.classifier = classifier; }

    @Override public void initialize(HardwareMap map) {
        sensor = map.get(RevColorSensorV3.class, NAME);
        sensor.setGain(GAIN);
        if (sensor instanceof com.qualcomm.robotcore.hardware.SwitchableLight) ((com.qualcomm.robotcore.hardware.SwitchableLight) sensor).enableLight(true);
    }

    /** One reading (call once per loop). */
    public BallColorClassifier.Sample read() {
        NormalizedRGBA c = sensor.getNormalizedColors();
        last = new BallColorClassifier.Sample(c.red, c.green, c.blue, sensor.getDistance(DistanceUnit.MM));
        return last;
    }

    public BallColorClassifier.Sample last() { return last; }

    public boolean taught() { return classifier != null; }

    public boolean present() { return classifier != null && classifier.present(last); }

    /** Pollen-only events ({@link org.firstinspires.ftc.teamcode.match.GameScope#POLLEN_ONLY}): any ball present is POLLEN. */
    @Override public BallType classify() {
        if (classifier == null) return null;
        if (org.firstinspires.ftc.teamcode.match.GameScope.POLLEN_ONLY) return classifier.present(last) ? BallType.POLLEN : null;
        return classifier.classify(last);
    }

    public BallColorClassifier classifier() { return classifier; }
}
