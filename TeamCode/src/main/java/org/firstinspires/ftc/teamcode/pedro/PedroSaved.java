package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.auto.SimpleAutoStorage;
import org.firstinspires.ftc.teamcode.setup.BringUpStorage;
import org.firstinspires.ftc.teamcode.setup.DriveDirections;
import org.firstinspires.ftc.teamcode.setup.MatchSettings;

import java.util.Map;

/**
 * AutoTune results, saved on the Control Hub by the tuners themselves, so nothing has to be pasted into
 * {@link PedroTuned} or rebuilt. Wheel directions are the ones from "BIOBUZZ Tuning" page 1.
 */
public final class PedroSaved {
    private static final String FILE = "biobuzz_pedro.txt";
    private static final int COUNT = 17;

    private PedroSaved() { }

    /** What is still missing before Pedro can drive, or "" when everything is tuned. */
    public static String missing() {
        MatchSettings s = MatchSettings.load();
        if (s.podsSwapped) return "swap the Pinpoint plugs, then run Pinpoint Tuner";
        if (!s.pinpointTuned) return "run Pinpoint Tuner";
        return foresight() == null ? "run Foresight Tuner" : "";
    }

    public static void saveWheels(boolean fl, boolean bl, boolean fr, boolean br) {
        Map<String, String> all = SimpleAutoStorage.load();
        all.put("REVERSE_FRONT_LEFT", Boolean.toString(fl));
        all.put("REVERSE_BACK_LEFT", Boolean.toString(bl));
        all.put("REVERSE_FRONT_RIGHT", Boolean.toString(fr));
        all.put("REVERSE_BACK_RIGHT", Boolean.toString(br));
        SimpleAutoStorage.save(all);
    }

    static void applyWheels() {
        boolean[] r = DriveDirections.reversed();
        PedroTuned.drivetrainConfig.frontLeftDirection.set(r[0] ? Direction.REVERSE : Direction.FORWARD);
        PedroTuned.drivetrainConfig.backLeftDirection.set(r[1] ? Direction.REVERSE : Direction.FORWARD);
        PedroTuned.drivetrainConfig.frontRightDirection.set(r[2] ? Direction.REVERSE : Direction.FORWARD);
        PedroTuned.drivetrainConfig.backRightDirection.set(r[3] ? Direction.REVERSE : Direction.FORWARD);
    }

    public static void savePinpoint(boolean xReversed, boolean yReversed, double xOffset, double yOffset, boolean swingArm) {
        MatchSettings s = MatchSettings.load();
        s.podsSwapped = false;
        s.xReversed = xReversed;
        s.yReversed = yReversed;
        s.podX = xOffset;
        s.podY = yOffset;
        s.swingArmPods = swingArm;
        s.odometryDone = s.pinpointTuned = true;
        s.save();
    }

    /** Null until Pinpoint Tuner has been run. */
    static PinpointConfig pinpoint() {
        final MatchSettings s = MatchSettings.load();
        if (!s.pinpointTuned) return null;
        return new PinpointConfig(c -> {
            c.name.set(PedroConstants.PINPOINT_NAME);
            c.podType.set(s.swingArmPods ? GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD : GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            c.xPodDirection.set(s.xReversed ? EncoderDirection.REVERSED : EncoderDirection.FORWARD);
            c.yPodDirection.set(s.yReversed ? EncoderDirection.REVERSED : EncoderDirection.FORWARD);
            c.xPodOffset.set(s.podX);
            c.yPodOffset.set(s.podY);
            c.offsetUnits.set(DistanceUnit.INCH);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
        });
    }

    /** Order: see {@link #foresight()}. */
    public static void saveForesight(double... v) {
        if (v.length != COUNT) throw new IllegalArgumentException("Expected " + COUNT + " values");
        StringBuilder text = new StringBuilder();
        for (double x : v) text.append(x).append('\n');
        BringUpStorage.write(FILE, text.toString());
    }

    /** Null until Foresight Tuner has been run. Builds the same config its Java tab prints. */
    static ForesightConfig foresight() {
        String text = BringUpStorage.read(FILE);
        if (text == null) return null;
        String[] lines = text.trim().split("\\s+");
        if (lines.length != COUNT) return null;
        final double[] v = new double[COUNT];
        try { for (int i = 0; i < COUNT; i++) v[i] = Double.parseDouble(lines[i]); } catch (NumberFormatException e) { return null; }
        return new ForesightConfig(c -> {
            c.forwardTranslational.set(Controller.piecewise(Controller.proportional(v[1])).put(2.5, Controller.proportional(v[0])));
            c.strafeTranslational.set(Controller.piecewise(Controller.proportional(v[3])).put(2.5, Controller.proportional(v[2])));
            c.coast.set(Controller.proportionalFeedforward(v[4]));
            c.brake.set(Controller.proportionalFeedforward(v[5]));
            c.headingFeedback.set(Controller.proportional(v[6]));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(v[7], v[8]));
            c.linearBrakeCoefficients.set(Matrix.diag(v[9], v[10]));
            c.quadraticBrakeCoefficients.set(Matrix.diag(v[11], v[12]));
            c.maxAchievableForwardVelocity.set(v[13]);
            c.maxAchievableStrafeVelocity.set(v[14]);
            c.naturalForwardDeceleration.set(v[15]);
            c.naturalStrafeDeceleration.set(v[16]);
        });
    }
}
