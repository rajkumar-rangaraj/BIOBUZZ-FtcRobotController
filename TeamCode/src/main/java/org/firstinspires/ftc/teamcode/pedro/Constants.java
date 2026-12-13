package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.teamcode.biobuzz.BioBuzzConstants.*;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Pedro Pathing 3 setup for the BIOBUZZ robot.
 * Tune with AutoTune (http://192.168.43.1:10158 while on the robot Wi-Fi): Mecanum -> Pinpoint -> Foresight -> Tests,
 * then paste the generated values here and set {@link #FORESIGHT_TUNED} to true.
 */
public class Constants {

    /** Field Tour refuses to drive until the Foresight values below come from the AutoTune Foresight procedure. */
    public static final boolean FORESIGHT_TUNED = true;

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(LEFT_FRONT_DRIVE);
        c.backLeftName.set(LEFT_BACK_DRIVE);
        c.frontRightName.set(RIGHT_FRONT_DRIVE);
        c.backRightName.set(RIGHT_BACK_DRIVE);
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);    // same as BioBuzzRobot
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);
    });

    /** From the AutoTune Pinpoint procedure, 2026-12-12 after the Pinpoint was re-mounted (was -1.29 / -7.27 in, Y FORWARD on 4 Nov). */
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(PINPOINT);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-4.501968744232899);
        c.yPodOffset.set(-5.643996591643085);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    /** From the AutoTune Foresight procedure, 2026-12-12. */
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.23248847219210655);
        Controller secondaryTranslationalForward = Controller.proportional(0.08589827826859457);
        Controller primaryTranslationalLateral = Controller.proportional(0.2839178245179139);
        Controller secondaryTranslationalLateral = Controller.proportional(0.1049000497353769);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.017426918658317397));
        c.brake.set(Controller.proportionalFeedforward(0.014812880859569787));

        c.headingFeedback.set(Controller.proportional(3.9254357633787946));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05517383539940761, 0.0034377264834969654));

        c.linearBrakeCoefficients.set(Matrix.diag(0.0949190287072794, 5.116932619249708E-4));
        c.quadraticBrakeCoefficients.set(Matrix.diag(9.030619377848472E-4, 4.932979818430589E-4));

        c.maxAchievableForwardVelocity.set(60.642646324172176);
        c.maxAchievableStrafeVelocity.set(49.605121061436634);
        c.naturalForwardDeceleration.set(28.2075025264506);
        c.naturalStrafeDeceleration.set(56.55021903690123);
    });

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig));
    }
}
