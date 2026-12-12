package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.localization.LocalizationConfig;

/**
 * Field places for the LR1 TeleOp in PEDRO coordinates: inches, origin in the field corner, (72, 72) = field centre,
 * same axes as the field-centre frame of teamcode.auto.AutoField / fieldtour.FieldMap (+x toward the BLUE alliance
 * wall, +y = LEFT seen from the RED alliance station, heading CCW from +x in radians) - exactly the conversion LR1 AUTO
 * uses (Pedro = centre frame + 72). Everything is written for RED; BLUE = RED turned 180 deg about the field centre
 * ({@link #forAlliance}). Pure Java.
 *
 * Sources: AutoField (official field CAD, 7 Nov 2026) and the old robot's PpConstants CELL_A / CELL_B (Pedro AUTO logs,
 * 13-14 Nov). VERIFY = not measured for LR1 yet.
 */
public final class FieldConstants {
    private FieldConstants() {
    }

    public enum Alliance { RED, BLUE }

    /** which CELL of our HIVE is the target (the HIVE tips: after a TIP the other one is up) */
    public enum Cell { AUDIENCE, REAR }

    public static final double FIELD_IN = 144.0;
    public static final double CENTRE_IN = 72.0;

    /** a field point / pose in Pedro inches (heading radians) */
    public static final class Pose {
        public final double x, y, headingRad;

        public Pose(double x, double y, double headingRad) {
            this.x = x;
            this.y = y;
            this.headingRad = headingRad;
        }

        /** the same place for the other alliance: 180 deg about the field centre */
        public Pose mirror() {
            return new Pose(FIELD_IN - x, FIELD_IN - y, headingRad + Math.PI);
        }

        @Override
        public String toString() {
            return String.format(java.util.Locale.US, "(%.1f, %.1f in, %.0f deg)", x, y, Math.toDegrees(headingRad));
        }
    }

    public static Pose forAlliance(Pose red, Alliance a) {
        return a == Alliance.RED ? red : red.mirror();
    }

    // ---- RED HIVE (centre frame: the RED HIVE hangs at x -12.7, y +2.6; FieldMap.Place.RED_HIVE) ----

    /**
     * RED AUDIENCE CELL opening centre (the CELL that is UP at the start; its opening faces the AUDIENCE wall, -y).
     * Centre frame (-12.5, -17.0) from the old robot's AUTO logs (PpConstants.CELL_A). VERIFY on the practice HIVE.
     * ONE CELL source: lr1.localization.LocalizationConfig.CELL_A / CELL_B (camera fixes), shifted to Pedro here; the
     * TeleOp and LR1 AUTO (lr1.auto.AutoAim) both aim at {@link #cell}.
     */
    public static final Pose RED_CELL_AUDIENCE = new Pose(LocalizationConfig.pedro(LocalizationConfig.CELL_A_X),
            LocalizationConfig.pedro(LocalizationConfig.CELL_A_Y), -Math.PI / 2);
    /** RED REAR CELL opening centre, opening faces the REAR wall (+y). Centre (-12.5, +16.5) (PpConstants.CELL_B). VERIFY */
    public static final Pose RED_CELL_REAR = new Pose(LocalizationConfig.pedro(LocalizationConfig.CELL_B_X),
            LocalizationConfig.pedro(LocalizationConfig.CELL_B_Y), Math.PI / 2);

    /**
     * RED start mark = lr1.localization.StartPoses (the ONE start-pose source, review 1 Dec: AUTO, the fused
     * localizer's resetToStart and this TeleOp all use it). 13 Dec: REAR bumper against the audience wall in front of
     * the up CELL, INTAKE toward the HIVE, tracking centre 7.99 in (CAD 213.5 - 10.5 mm) off the wall. VERIFY on the
     * tape mark.
     */
    public static final Pose RED_START = new Pose(
            org.firstinspires.ftc.teamcode.lr1.localization.StartPoses.RED_X,
            org.firstinspires.ftc.teamcode.lr1.localization.StartPoses.RED_Y,
            org.firstinspires.ftc.teamcode.lr1.localization.StartPoses.RED_HEADING);

    /** the target CELL for an alliance; {@link Pose#headingRad} = the direction its opening faces (out of the CELL) */
    public static Pose cell(Alliance a, Cell c) {
        return forAlliance(c == Cell.AUDIENCE ? RED_CELL_AUDIENCE : RED_CELL_REAR, a);
    }

    public static Pose start(Alliance a) {
        return forAlliance(RED_START, a);
    }

    /**
     * Field heading the driver calls "forward" (pushing the left stick away from them): RED stands at the RED wall
     * (-x) and looks toward +x (0 rad); BLUE looks toward -x (pi). The heading-reset button sets this heading.
     * VERIFY at the event: which wall the drive team really stands at.
     */
    public static double driverForwardRad(Alliance a) {
        return a == Alliance.RED ? 0.0 : Math.PI;
    }
}
