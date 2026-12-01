package org.firstinspires.ftc.teamcode.lr1.localization;

import org.firstinspires.ftc.teamcode.auto.AutoField;

/**
 * Start poses for {@link LR1Localizer#resetToStart()} in the Pedro field frame (inches, radians). Pure Java.
 *
 * Start = the BIOBUZZ CELL-wall start the LR1 AUTO uses (AutoField.START_CELL_WALL: in front of our up CELL, intake
 * bumper against the audience wall, facing the audience), with LR1's own length: CAD front extreme +240 mm and the
 * Pinpoint tracking centre 10.5 mm behind the CAD origin -> tracking centre 250.5 mm (9.86 in) off the wall. BLUE = RED
 * turned 180 deg about the field centre (AutoField.Pose.mirror). VERIFY: put the robot on the tape mark and compare
 * with the camera fix in the LR1 Localization + AprilTag Test (LR1AutoBase still uses AutoField's 9 in placeholder).
 */
public final class StartPoses {
    private StartPoses() {
    }

    /** intake bumper (CAD +240 mm) to the tracking centre (-10.5 mm). VERIFY with a tape measure */
    public static final double FRONT_TO_TRACKING_IN = (240.0 + 10.5) * LocalizationConfig.MM;

    public static final double RED_X = LocalizationConfig.pedro(AutoField.CELL_X);
    public static final double RED_Y = LocalizationConfig.pedro(-AutoField.WALL_IN + FRONT_TO_TRACKING_IN);
    public static final double RED_HEADING = Math.toRadians(AutoField.FACE_AUDIENCE);

    public static final double BLUE_X = 2 * LocalizationConfig.PEDRO_OFFSET_IN - RED_X;
    public static final double BLUE_Y = 2 * LocalizationConfig.PEDRO_OFFSET_IN - RED_Y;
    public static final double BLUE_HEADING = RED_HEADING + Math.PI;

    /** {x, y, heading} */
    public static double[] forAlliance(AutoField.Alliance a) {
        return a == AutoField.Alliance.BLUE ? new double[]{BLUE_X, BLUE_Y, BLUE_HEADING}
                : new double[]{RED_X, RED_Y, RED_HEADING};
    }
}
