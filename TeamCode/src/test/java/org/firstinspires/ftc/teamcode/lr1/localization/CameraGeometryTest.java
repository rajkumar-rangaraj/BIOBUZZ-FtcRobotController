package org.firstinspires.ftc.teamcode.lr1.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class CameraGeometryTest {
    private static final double E = 1e-9;
    private static final CameraGeometry.Mount M = CameraGeometry.standard();

    @Test
    public void portraitRollPutsTheFloorOnTheRightEdgeOfTheRawFrame() {
        // a point BELOW the lens axis (body up < 0) shows on the image RIGHT (sensor x > 0), one to the RIGHT of the
        // camera shows at the image TOP (sensor z > 0)
        double[] below = CameraGeometry.bodyToSensor(0, 40, -5, 90);
        assertEquals(5, below[0], E);
        assertEquals(0, below[2], E);
        double[] right = CameraGeometry.bodyToSensor(5, 40, 0, 90);
        assertEquals(0, right[0], E);
        assertEquals(5, right[2], E);
        double[] back = CameraGeometry.sensorToBody(below[0], below[1], below[2], 90);
        assertEquals(0, back[0], E);
        assertEquals(-5, back[2], E);
    }

    @Test
    public void tiltLiftsTheLensAxis() {
        double[] lv = CameraGeometry.bodyToLevel(0, 40, 0, 25);
        assertEquals(40 * Math.cos(Math.toRadians(25)), lv[0], E);
        assertEquals(40 * Math.sin(Math.toRadians(25)), lv[2], E);
    }

    @Test
    public void lensFollowsTheTurret() {
        double[] l = CameraGeometry.lensInRobot(M, 180);
        assertEquals(LocalizationConfig.TURRET_AXIS_FWD_IN - LocalizationConfig.CAM_FWD_IN, l[0], E);
        assertEquals(-LocalizationConfig.CAM_LEFT_IN, l[1], E);
        double[] l90 = CameraGeometry.lensInRobot(M, 90);          // CCW +: the shot points LEFT
        assertEquals(LocalizationConfig.TURRET_AXIS_FWD_IN - LocalizationConfig.CAM_LEFT_IN, l90[0], E);
        assertEquals(LocalizationConfig.CAM_FWD_IN, l90[1], E);
    }

    @Test
    public void handWorkedCaseTurret180Heading0() {
        // robot at (40, 70) facing +x, turret straight back: a point 30 in straight behind the lens, at lens height
        double[] lens = CameraGeometry.lensInRobot(M, 180);
        double px = 40 + lens[0] - 30, py = 70 + lens[1];
        double[] s = CameraGeometry.expectedSensor(M, 40, 70, 0, 180, px, py, LocalizationConfig.CAM_HEIGHT_IN);
        assertEquals(0, CameraGeometry.bearingDeg(M, s[0], s[1], s[2]), 1e-9);
        assertEquals(30, CameraGeometry.floorRange(M, s[0], s[1], s[2]), 1e-9);
        // lens tilted 25 deg up: the point is BELOW the axis -> raw (portrait) image right, centred top-bottom
        assertEquals(30 * Math.sin(Math.toRadians(25)), s[0], 1e-9);
        assertEquals(0, s[2], 1e-9);
        double[] r = CameraGeometry.robotFromSighting(M, s[0], s[1], s[2], 180, 0, px, py);
        assertEquals(40, r[0], 1e-9);
        assertEquals(70, r[1], 1e-9);
    }

    @Test
    public void roundTripAtTurret10_180_350AndAnyHeading() {
        double cellX = 59.5, cellY = 55.0, cellZ = LocalizationConfig.CELL_UP_HEIGHT_IN;
        double[][] robots = {{59.3, 11.4}, {30, 20}, {100, 30}};
        for (double turret : new double[]{10, 180, 350}) {
            for (double hDeg : new double[]{-90, 0, 37, 179}) {
                for (double[] rb : robots) {
                    double h = Math.toRadians(hDeg);
                    double[] s = CameraGeometry.expectedSensor(M, rb[0], rb[1], h, turret, cellX, cellY, cellZ);
                    double[] r = CameraGeometry.robotFromSighting(M, s[0], s[1], s[2], turret, h, cellX, cellY);
                    String at = "turret " + turret + " heading " + hDeg;
                    assertEquals(at, rb[0], r[0], 1e-9);
                    assertEquals(at, rb[1], r[1], 1e-9);
                    assertEquals(at, cellZ, r[2], 1e-9);
                }
            }
        }
    }

    @Test
    public void turret10And350LookToOppositeSides() {
        // robot at the RED start facing the audience (-y): the CELL is behind it (+y). Turret 10 / 350 look almost
        // forward, i.e. away from the CELL: the bearing to it is ~+-170 deg (not in view) and of opposite sign
        double h = Math.toRadians(-90);
        double[] s10 = CameraGeometry.expectedSensor(M, 59.3, 11.4, h, 10, 59.5, 55.0, 51.4);
        double[] s350 = CameraGeometry.expectedSensor(M, 59.3, 11.4, h, 350, 59.5, 55.0, 51.4);
        double b10 = CameraGeometry.bearingDeg(M, s10[0], s10[1], s10[2]);
        double b350 = CameraGeometry.bearingDeg(M, s350[0], s350[1], s350[2]);
        assertTrue(b10 + " " + b350, Math.abs(b10) > 160 && Math.abs(b350) > 160 && Math.signum(b10) != Math.signum(b350));
        double[] s180 = CameraGeometry.expectedSensor(M, 59.3, 11.4, h, 180, 59.5, 55.0, 51.4);
        assertTrue(Math.abs(CameraGeometry.bearingDeg(M, s180[0], s180[1], s180[2])) < 10);
    }

    @Test
    public void oneDegreeOfTurretErrorMovesTheFixAbout0p8In() {
        double h = Math.toRadians(-90);
        double[] s = CameraGeometry.expectedSensor(M, 59.3, 11.4, h, 180, 59.5, 55.0, 51.4);
        double[] good = CameraGeometry.robotFromSighting(M, s[0], s[1], s[2], 180, h, 59.5, 55.0);
        double[] off = CameraGeometry.robotFromSighting(M, s[0], s[1], s[2], 181, h, 59.5, 55.0);
        double moved = Math.hypot(off[0] - good[0], off[1] - good[1]);
        assertTrue("moved " + moved, moved > 0.4 && moved < 1.2);
    }

    /**
     * 13 Dec: HOME = FRONT. The camera math takes the turret angle in the SAME convention as TurretMath (0 = shooter
     * over the intake, + = CCW, signed now): on the mark (0) at the new start the lens looks straight at our CELL and
     * the sighting gives the start pose back; a signed angle and its 360-off twin give the same result.
     */
    @Test
    public void onTheMarkAtTheNewStartTheCameraLooksAtTheCellAndGivesTheStartBack() {
        double cellX = LocalizationConfig.pedro(LocalizationConfig.CELL_A_X);
        double cellY = LocalizationConfig.pedro(LocalizationConfig.CELL_A_Y);
        double turret = org.firstinspires.ftc.teamcode.lr1.logic.TurretMath.MARK_DEG;
        double[] s = CameraGeometry.expectedSensor(M, StartPoses.RED_X, StartPoses.RED_Y, StartPoses.RED_HEADING,
                turret, cellX, cellY, 50.0);
        assertTrue("the CELL is in front of the lens", s[1] > 0);
        assertEquals(0, CameraGeometry.bearingDeg(M, s[0], s[1], s[2]), 8.0);   // lens 4.35 in left of the shot line
        double[] r = CameraGeometry.robotFromSighting(M, s[0], s[1], s[2], turret, StartPoses.RED_HEADING, cellX,
                cellY);
        assertEquals(StartPoses.RED_X, r[0], 1e-9);
        assertEquals(StartPoses.RED_Y, r[1], 1e-9);
        assertEquals(50.0, r[2], 1e-9);
        for (double t : new double[]{-30, -89, 45}) {
            double[] a = CameraGeometry.robotFromSighting(M, 3, 40, 10, t, 0.4, cellX, cellY);
            double[] b = CameraGeometry.robotFromSighting(M, 3, 40, 10, t + 360, 0.4, cellX, cellY);
            assertEquals(a[0], b[0], 1e-9);
            assertEquals(a[1], b[1], 1e-9);
        }
    }
}