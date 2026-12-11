package org.firstinspires.ftc.teamcode.lr1.auto;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.lr1.localization.LocalizationConfig;
import org.firstinspires.ftc.teamcode.lr1.localization.StartPoses;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.firstinspires.ftc.teamcode.lr1.teleop.FieldConstants;
import org.firstinspires.ftc.teamcode.lr1.teleop.ShotSolver;
import org.firstinspires.ftc.teamcode.lr1.teleop.TeleOpConfig;

/**
 * LR1 AUTO aim (review 4 #1), pure Java. AUTO works in the AutoField frame (origin field centre); the CELL and the shot
 * geometry are the TeleOp's: {@link FieldConstants#cell} (AUDIENCE = the CELL that is up at the start) and
 * {@link ShotSolver} (turret axis 31.5 mm behind the tracking centre, table distance = axis distance - 42 mm,
 * {@link ShotSolver#distanceOk} = never a clamped RPM). Pedro = AutoField + 72 in on both axes
 * ({@link LocalizationConfig#pedro}).
 */
public final class AutoAim {
    private AutoAim() {
    }

    public static FieldConstants.Alliance teleOpAlliance(AutoField.Alliance a) {
        return a == AutoField.Alliance.BLUE ? FieldConstants.Alliance.BLUE : FieldConstants.Alliance.RED;
    }

    /** the AUTO target: our AUDIENCE CELL, Pedro frame (the ONE CELL source the TeleOp uses too) */
    public static FieldConstants.Pose cell(AutoField.Alliance a) {
        return FieldConstants.cell(teleOpAlliance(a), FieldConstants.Cell.AUDIENCE);
    }

    /** the start pose (StartPoses, the ONE start-pose source) in the AutoField frame */
    public static AutoField.Pose start(AutoField.Alliance a) {
        return new AutoField.Pose(StartPoses.RED_X - LocalizationConfig.PEDRO_OFFSET_IN,
                StartPoses.RED_Y - LocalizationConfig.PEDRO_OFFSET_IN, Math.toDegrees(StartPoses.RED_HEADING))
                .forAlliance(a);
    }

    /**
     * Shot solution from an AutoField-frame pose. AUTO only shoots standing (it never drives in SPIN_UP / SHOOT), so
     * the velocity and yaw rate are 0 and there is no aim trim.
     */
    public static ShotSolver solve(ShotSolver s, AutoField.Pose here, AutoField.Alliance a, ShotTable table,
                                   TeleOpConfig cfg) {
        if (here == null) {
            return s.solve(Double.NaN, Double.NaN, Double.NaN, 0, 0, 0, null, table, cfg, 0);
        }
        return s.solve(LocalizationConfig.pedro(here.x), LocalizationConfig.pedro(here.y),
                Math.toRadians(here.headingDeg), 0, 0, 0, cell(a), table, cfg, 0);
    }
}
