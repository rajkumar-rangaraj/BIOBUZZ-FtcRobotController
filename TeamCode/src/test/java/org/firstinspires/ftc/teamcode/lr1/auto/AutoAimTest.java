package org.firstinspires.ftc.teamcode.lr1.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.lr1.localization.StartPoses;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.firstinspires.ftc.teamcode.lr1.teleop.FieldConstants;
import org.firstinspires.ftc.teamcode.lr1.teleop.ShotSolver;
import org.firstinspires.ftc.teamcode.lr1.teleop.TeleOpConfig;
import org.junit.Test;

public class AutoAimTest {
    private final ShotTable table = ShotTable.lr1();
    private final TeleOpConfig cfg = new TeleOpConfig();

    @Test
    public void fromBothStartPosesTheCellIsStraightOverTheIntakeAndInsideTheTable() {
        for (AutoField.Alliance a : AutoField.Alliance.values()) {
            ShotSolver s = AutoAim.solve(new ShotSolver(), AutoAim.start(a), a, table, cfg);
            assertTrue(a + " valid", s.valid);
            // 13 Dec: intake toward the HIVE, turret HOME = FRONT: the CELL is at turret ~0, the middle of -90..+90
            assertEquals(a + " turret", 0.0, s.turretWantedDeg, 1.0);
            assertEquals(a + " legal = wanted", s.turretWantedDeg, s.turretLegalDeg, 1e-9);
            assertTrue(a + " in turret range", s.turretInRange);
            // the turret axis is now on the wall side of the tracking centre: 4.3 in further than the old 40.8
            assertEquals(a + " table distance", 45.1, s.distanceIn, 1.0);
            assertTrue(a + " distance inside the table", s.distanceOk);
            assertTrue(a + " geometry " + s.geometryProblem(), s.geometryOk());
            assertTrue(a + " rpm from the table, not the clamped end", s.rpm > 0 && s.rpm < table.rpmAt(36.0));
        }
    }

    @Test
    public void autoStartAndCellAreTheTeleOpOnesInPedro() {
        AutoField.Pose red = AutoAim.start(AutoField.Alliance.RED);
        assertEquals(StartPoses.RED_X, red.x + 72, 1e-9);
        assertEquals(StartPoses.RED_Y, red.y + 72, 1e-9);
        AutoField.Pose blue = AutoAim.start(AutoField.Alliance.BLUE);
        assertEquals(StartPoses.BLUE_X, blue.x + 72, 1e-9);
        assertEquals(StartPoses.BLUE_Y, blue.y + 72, 1e-9);
        assertEquals(-90.0, blue.headingDeg, 1e-9);
        assertEquals(90.0, red.headingDeg, 1e-9);
        FieldConstants.Pose cell = AutoAim.cell(AutoField.Alliance.BLUE);
        FieldConstants.Pose tele = FieldConstants.cell(FieldConstants.Alliance.BLUE, FieldConstants.Cell.AUDIENCE);
        assertEquals(tele.x, cell.x, 1e-9);
        assertEquals(tele.y, cell.y, 1e-9);
        // the CELL is ~45.5 in straight ahead of the start (7.99 in tracking centre to the wall)
        assertEquals(45.5, Math.hypot(cell.x - StartPoses.BLUE_X, cell.y - StartPoses.BLUE_Y), 0.5);
    }

    @Test
    public void closerThanTheTableIsNoShot() {
        // 30 in from the CELL: below the 36 in table end - the RPM would be clamped, so no shot
        FieldConstants.Pose cell = AutoAim.cell(AutoField.Alliance.RED);
        AutoField.Pose close = new AutoField.Pose(cell.x - 72, cell.y - 72 - 30, 90);
        ShotSolver s = AutoAim.solve(new ShotSolver(), close, AutoField.Alliance.RED, table, cfg);
        assertFalse(s.distanceOk);
        assertFalse(s.geometryOk());
    }

    /** the PARK AUTOs' ALLIANCE-WALL start (intake toward the HIVE) also sees our CELL inside -90..+90 */
    @Test
    public void fromTheAllianceWallStartTheCellIsInsideTheTurretRange() {
        for (AutoField.Alliance a : AutoField.Alliance.values()) {
            ShotSolver s = AutoAim.solve(new ShotSolver(), ParkPlan.start(a, AutoField.Start.ALLIANCE_WALL), a, table,
                    cfg);
            assertTrue(a + " valid", s.valid);
            assertTrue(a + " in turret range " + s.turretWantedDeg, s.turretInRange);
            assertEquals(a + " turret", -19.0, s.turretWantedDeg, 2.0);
        }
    }
}