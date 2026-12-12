package org.firstinspires.ftc.teamcode.lr1.localization;

import org.firstinspires.ftc.teamcode.auto.AutoField;

/**
 * Start poses for {@link LR1Localizer#resetToStart()} in the Pedro field frame (inches, radians). Pure Java.
 *
 * 13 Dec (coach): the robot starts with the INTAKE FACING THE HIVE - turned 180 deg from the old start. Start = the
 * CELL-WALL tape mark on the AUDIENCE wall (the same spot as before: AutoField.CELL_X, straight in front of our up
 * CELL), now with the REAR bumper (launcher side) against the audience wall and the intake toward the HIVE (+y,
 * heading +90 deg for RED). LR1's own length: CAD rear extreme -213.5 mm and the Pinpoint tracking centre 10.5 mm
 * behind the CAD origin -> tracking centre 203 mm (7.99 in) off the wall (it was 250.5 mm / 9.86 in with the intake
 * on the wall). BLUE = RED turned 180 deg about the field centre (AutoField.Pose.mirror). VERIFY: put the robot on the
 * tape mark and compare with the camera fix in the LR1 Localization + AprilTag Test.
 */
public final class StartPoses {
    private StartPoses() {
    }

    /** intake bumper (CAD +240 mm) to the tracking centre (-10.5 mm). VERIFY with a tape measure */
    public static final double FRONT_TO_TRACKING_IN = (240.0 + 10.5) * LocalizationConfig.MM;
    /** rear bumper (CAD -213.5 mm) to the tracking centre (-10.5 mm) = TourPlan.REAR_IN. VERIFY with a tape measure */
    public static final double REAR_TO_TRACKING_IN = (213.5 - 10.5) * LocalizationConfig.MM;
    /** RED start heading: intake toward the HIVE / rear wall (+y), rear bumper on the audience wall */
    public static final double RED_HEADING_DEG = 90.0;

    /** the INIT line every LR1 TeleOp / AUTO (not the FLOWER AUTO) shows for this start */
    public static final String INIT_TEXT = "CELL WALL tape mark on the AUDIENCE wall (in front of our up CELL): "
            + "REAR bumper ON the wall, INTAKE toward the HIVE";

    public static final double RED_X = LocalizationConfig.pedro(AutoField.CELL_X);
    public static final double RED_Y = LocalizationConfig.pedro(-AutoField.WALL_IN + REAR_TO_TRACKING_IN);
    public static final double RED_HEADING = Math.toRadians(RED_HEADING_DEG);

    public static final double BLUE_X = 2 * LocalizationConfig.PEDRO_OFFSET_IN - RED_X;
    public static final double BLUE_Y = 2 * LocalizationConfig.PEDRO_OFFSET_IN - RED_Y;
    public static final double BLUE_HEADING = RED_HEADING + Math.PI;

    /** {x, y, heading} */
    public static double[] forAlliance(AutoField.Alliance a) {
        return a == AutoField.Alliance.BLUE ? new double[]{BLUE_X, BLUE_Y, BLUE_HEADING}
                : new double[]{RED_X, RED_Y, RED_HEADING};
    }
}