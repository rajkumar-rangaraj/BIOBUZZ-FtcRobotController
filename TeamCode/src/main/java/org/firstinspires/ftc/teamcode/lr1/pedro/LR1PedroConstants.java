package org.firstinspires.ftc.teamcode.lr1.pedro;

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
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;

/**
 * Pedro Pathing 3 (com.pedropathing:revhub 3.0.2 + tuning 1.0.3, the same version as the BIOBUZZ robot) set-up for
 * LR1. Tuning order and where each number comes from: PEDRO_SETUP.md (next to this package).
 *
 * Every value marked TUNE is a START value. Run the AutoTune procedures "LR1 ..." at http://192.168.43.1:10158
 * (robot Wi-Fi), paste the generated code here, then set {@link #FORESIGHT_TUNED} = true.
 */
public final class LR1PedroConstants {
    private LR1PedroConstants() {
    }

    /** LR1 autos refuse to follow paths until the Foresight values below come from the LR1 Foresight Tuner. TUNE */
    public static final boolean FORESIGHT_TUNED = false;

    /**
     * CAD v13 estimate (weigh the robot: TEST_PLAN M1). Pedro 3 / Foresight has no mass setting (it measures the real
     * deceleration instead); kept here so it is written down next to the drive numbers.
     */
    public static final double ROBOT_MASS_KG = LR1Config.ROBOT_MASS_KG;

    /** Directions = LR1Hardware (left side reversed). TUNE: LR1 Mecanum Tuner / LR1 Component Test "Drive". */
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(LR1Config.FL);
        c.backLeftName.set(LR1Config.BL);
        c.frontRightName.set(LR1Config.FR);
        c.backRightName.set(LR1Config.BR);
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);    // 3 Dec robot test: fronts flipped (front vs back fought)
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);
    });

    /**
     * goBILDA Pinpoint, 2 x 4-bar pods (SOFTWARE_PLAN "Pinpoint (v13)", REVIEWS v13). Pedro passes these straight to
     * GoBildaPinpointDriver.setOffsets(x, y): goBILDA convention
     *   xPodOffset = how far SIDEWAYS of the tracking centre the X (forward) pod is, LEFT = +   -> +30 mm
     *   yPodOffset = how far FORWARD of the tracking centre the Y (strafe) pod is, FORWARD = + -> -174 mm (behind)
     * Encoder directions: TUNE with LR1PinpointTest (push forward = X up, push LEFT = Y up) or the LR1 Pinpoint Tuner.
     */
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(LR1Config.PINPOINT);
        c.podType.set(com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(LR1Config.PINPOINT_X_POD_OFFSET_MM);
        c.yPodOffset.set(LR1Config.PINPOINT_Y_POD_OFFSET_MM);
        c.offsetUnits.set(DistanceUnit.MM);
        c.xPodDirection.set(LR1Hardware.PINPOINT_X_DIR);               // TUNE
        c.yPodDirection.set(LR1Hardware.PINPOINT_Y_DIR);               // TUNE
        c.globalDistanceUnit.set(DistanceUnit.INCH);
    });

    /**
     * START values = the tuned BIOBUZZ numbers (4 Nov 2026). LR1 has other motors, mass and wheels: EVERY number here
     * must be replaced by the LR1 Foresight Tuner output. TUNE (all)
     */
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryForward = Controller.proportional(0.2163);       // TUNE
        Controller secondaryForward = Controller.proportional(0.0799);     // TUNE
        Controller primaryLateral = Controller.proportional(0.2724);       // TUNE
        Controller secondaryLateral = Controller.proportional(0.1006);     // TUNE

        c.forwardTranslational.set(Controller.piecewise(secondaryForward).put(2.5, primaryForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryLateral).put(2.5, primaryLateral));

        c.coast.set(Controller.proportionalFeedforward(0.0165));          // TUNE
        c.brake.set(Controller.proportionalFeedforward(0.0140));          // TUNE

        c.headingFeedback.set(Controller.proportional(3.93));             // TUNE
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.055, 0.0033)); // TUNE

        c.linearBrakeCoefficients.set(Matrix.diag(0.0749, 0.0769));       // TUNE
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013, 0.00098));   // TUNE

        c.maxAchievableForwardVelocity.set(60.0);   // in/s, TUNE (435 RPM, 104 mm wheels: ~94 in/s free, ~60 real)
        c.maxAchievableStrafeVelocity.set(48.0);    // in/s, TUNE
        c.naturalForwardDeceleration.set(30.0);     // in/s^2, TUNE
        c.naturalStrafeDeceleration.set(60.0);      // in/s^2, TUNE
    });

    public static Mecanum drivetrain(HardwareMap h) {
        return new Mecanum(h, drivetrainConfig);
    }

    public static PinpointLocalizer localizer(HardwareMap h) {
        return new PinpointLocalizer(h, localizerConfig);
    }

    public static Follower createFollower(HardwareMap h) {
        return new Follower(localizer(h), drivetrain(h), new Foresight(foresightConfig));
    }
}
