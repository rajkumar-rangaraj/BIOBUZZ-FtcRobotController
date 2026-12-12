package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.junit.Test;

public class ShotSolverTest {
    private final ShotTable table = ShotTable.lr1();
    private final TeleOpConfig cfg = new TeleOpConfig();
    private final FieldConstants.Pose cell = FieldConstants.cell(FieldConstants.Alliance.RED, FieldConstants.Cell.AUDIENCE);
    private final FieldConstants.Pose start = FieldConstants.start(FieldConstants.Alliance.RED);

    @Test
    public void stillAtTheStartAimsStraightOverTheIntakeAtTheTableRpm() {
        ShotSolver s = new ShotSolver().solve(start.x, start.y, start.headingRad, 0, 0, 0, cell, table, cfg, 0);
        assertTrue(s.valid);
        assertEquals(cell.x, s.goalX, 1e-12);
        assertEquals(cell.y, s.goalY, 1e-12);
        // from the turret axis (31.5 mm behind the tracking centre = AWAY from the CELL since 13 Dec), minus 42 mm
        double ax = start.x + Math.cos(start.headingRad) * cfg.turretAxisFwdIn;
        double ay = start.y + Math.sin(start.headingRad) * cfg.turretAxisFwdIn;
        assertEquals(Math.hypot(cell.x - ax, cell.y - ay) - 42.0 / 25.4, s.distanceIn, 1e-9);
        assertTrue("axis is further than the tracking centre here",
                s.distanceIn > Math.hypot(cell.x - start.x, cell.y - start.y) - 1.6);
        assertEquals(table.rpmAt(s.distanceIn), s.rpm, 1e-9);
        assertEquals(0, s.turretWantedDeg, 1.0);                  // 13 Dec: intake toward the HIVE, HOME = FRONT
        assertTrue(s.turretInRange);
        assertTrue(s.geometryOk());
        assertNull(s.geometryProblem());
    }

    @Test
    public void tableDistanceDependsOnWhichWayTheRobotFaces() {
        double d = 50, y = cell.y - d;
        ShotSolver back = new ShotSolver().solve(cell.x, y, -Math.PI / 2, 0, 0, 0, cell, table, cfg, 0);
        ShotSolver front = new ShotSolver().solve(cell.x, y, Math.PI / 2, 0, 0, 0, cell, table, cfg, 0);
        assertEquals(2 * Math.abs(cfg.turretAxisFwdIn), front.distanceIn - back.distanceIn, 1e-9);
    }

    @Test
    public void virtualGoalLeadsAgainstTheRobotVelocity() {
        double vx = 10, vy = -4;     // in/s
        ShotSolver s = new ShotSolver().solve(start.x, start.y, start.headingRad, vx, vy, 0, cell, table, cfg, 0);
        // converged fixed point: goal' = goal - v * tof(table distance from the release-time axis)
        double tof = table.tofAt(Math.hypot(s.goalX - s.axisX, s.goalY - s.axisY) - cfg.tableAxisOffsetIn);
        assertEquals(cell.x - vx * tof, s.goalX, 0.06);
        assertEquals(cell.y - vy * tof, s.goalY, 0.06);
        assertEquals(tof, s.tofS, 0.01);
        assertTrue(s.tofS > 0.3);
        assertTrue("stops at the tolerance, not at the cap", s.iterations < cfg.leadIterations);
        // the RPM is for the virtual distance, not the real one
        assertEquals(table.rpmAt(s.distanceIn), s.rpm, 1e-9);
        assertTrue(Math.abs(s.distanceIn - s.realDistanceIn) > 0.5);
        // the release is predicted 0.1 s ahead
        assertEquals(start.x + vx * cfg.releaseLeadS + Math.cos(start.headingRad) * cfg.turretAxisFwdIn, s.axisX,
                1e-9);
    }

    @Test
    public void virtualDistanceOutsideTheTableIsNeverOk() {
        ShotTable t = ShotTable.lr1();
        double y = cell.y - (t.maxDistance() + 5.0);         // beyond the far end (axis + 42 mm: ~2 in in)
        ShotSolver s = new ShotSolver().solve(cell.x, y, -Math.PI / 2, 0, 0, 0, cell, t, cfg, 0);
        assertFalse(s.distanceOk);
        assertEquals("clamped RPM only for spinning", t.rpmAt(t.maxDistance()), s.rpm, 1e-9);
    }

    @Test
    public void leadOffAimsAtTheRealCell() {
        cfg.leadEnabled = false;
        ShotSolver s = new ShotSolver().solve(start.x, start.y, start.headingRad, 10, 0, 0, cell, table, cfg, 0);
        assertEquals(cell.x, s.goalX, 1e-12);
        assertEquals(0.0, s.tofS, 1e-12);
    }

    @Test
    public void yawRateIsFedForwardAndLeadsTheAim() {
        ShotSolver still = new ShotSolver().solve(start.x, start.y, start.headingRad, 0, 0, 0, cell, table, cfg, 0);
        double w = Math.toRadians(45);   // robot turning CCW 45 deg/s -> the turret must turn -45 deg/s
        ShotSolver turning = new ShotSolver().solve(start.x, start.y, start.headingRad, 0, 0, w, cell, table, cfg, 0);
        assertEquals(-45.0, turning.turretRateDegS, 0.05);
        // aimed for the RELEASE heading (0.1 s later): the turret wants 4.5 deg less
        assertEquals(still.turretWantedDeg - 45.0 * cfg.releaseLeadS, turning.turretWantedDeg, 0.3);
        assertTrue(turning.yawOk);
        ShotSolver fast = new ShotSolver().solve(start.x, start.y, start.headingRad, 0, 0, Math.toRadians(120), cell,
                table, cfg, 0);
        assertFalse(fast.yawOk);
        assertFalse(fast.geometryOk());
    }

    @Test
    public void targetBehindIsOutOfTurretRange() {
        // robot with its BACK to the CELL: the CELL is at turret 180 = outside -90..+90 (13 Dec: HOME = FRONT)
        double h = Math.atan2(cell.y - start.y, cell.x - start.x) + Math.PI;
        ShotSolver s = new ShotSolver().solve(start.x, start.y, h, 0, 0, 0, cell, table, cfg, 0);
        assertTrue(s.valid);
        assertFalse(s.turretInRange);
        assertTrue(s.turretLegalDeg == TurretMath.MIN_DEG || s.turretLegalDeg == TurretMath.MAX_DEG);
        assertFalse(s.geometryOk());
        assertTrue(s.geometryProblem().startsWith("TARGET OUT OF TURRET RANGE"));
        assertEquals(180, Math.abs(s.turretWantedDeg), 1.0);
        // facing it, 30 deg to the side: back in range, through 0 on the negative side
        ShotSolver side = new ShotSolver().solve(start.x, start.y, h - Math.PI + Math.toRadians(30), 0, 0, 0, cell,
                table, cfg, 0);
        assertTrue(side.turretInRange);
        assertEquals(-30, side.turretWantedDeg, 1.0);            // the axis sits 1.2 in off the centre
        assertEquals(side.turretWantedDeg, side.turretLegalDeg, 1e-9);
    }

    @Test
    public void gatesSpeedDistanceAndOffAxis() {
        ShotSolver s = new ShotSolver().solve(start.x, start.y, start.headingRad, 30, 0, 0, cell, table, cfg, 0);
        assertFalse(s.speedOk);
        ShotSolver far = new ShotSolver().solve(cell.x, cell.y - 100, start.headingRad, 0, 0, 0, cell, table, cfg, 0);
        assertFalse(far.distanceOk);
        // 60 deg off the opening axis, 48 in away
        double a = cell.headingRad + Math.toRadians(60);
        ShotSolver side = new ShotSolver().solve(cell.x + 48 * Math.cos(a), cell.y + 48 * Math.sin(a), a + Math.PI,
                0, 0, 0, cell, table, cfg, 0);
        assertEquals(60, side.offAxisDeg, 1e-6);
        assertFalse(side.offAxisOk);
        assertNotNull(side.geometryProblem());
    }

    @Test
    public void nanNeverBecomesACommand() {
        ShotSolver s = new ShotSolver().solve(Double.NaN, start.y, start.headingRad, 0, 0, 0, cell, table, cfg, 0);
        assertFalse(s.valid);
        assertEquals(0.0, s.rpm, 0);
        assertEquals(0.0, s.turretRateDegS, 0);
        assertFalse(s.geometryOk());
        assertEquals("NO POSE", s.geometryProblem());
        assertFalse(new ShotSolver().solve(1, 2, 0, Double.POSITIVE_INFINITY, 0, 0, cell, table, cfg, 0).valid);
    }

    @Test
    public void blueIsRedTurnedAboutTheCentre() {
        FieldConstants.Pose bc = FieldConstants.cell(FieldConstants.Alliance.BLUE, FieldConstants.Cell.AUDIENCE);
        FieldConstants.Pose bs = FieldConstants.start(FieldConstants.Alliance.BLUE);
        assertEquals(144 - cell.x, bc.x, 1e-12);
        assertEquals(144 - cell.y, bc.y, 1e-12);
        ShotSolver r = new ShotSolver().solve(start.x, start.y, start.headingRad, 0, 0, 0, cell, table, cfg, 0);
        ShotSolver b = new ShotSolver().solve(bs.x, bs.y, bs.headingRad, 0, 0, 0, bc, table, cfg, 0);
        assertEquals(r.distanceIn, b.distanceIn, 1e-9);
        assertEquals(r.turretWantedDeg, b.turretWantedDeg, 1e-9);
    }
}
