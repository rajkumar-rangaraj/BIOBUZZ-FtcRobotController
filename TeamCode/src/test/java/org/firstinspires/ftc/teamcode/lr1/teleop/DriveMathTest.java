package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.lr1.logic.MecanumMix;
import org.junit.Test;

public class DriveMathTest {
    private final TeleOpConfig cfg = new TeleOpConfig();
    private static final double RED_FWD = FieldConstants.driverForwardRad(FieldConstants.Alliance.RED);
    private static final double BLUE_FWD = FieldConstants.driverForwardRad(FieldConstants.Alliance.BLUE);

    @Test
    public void robotFacingAwayFromTheDriverIsUnchanged() {
        double[] r = DriveMath.fieldToRobot(1, 0, RED_FWD, RED_FWD);
        assertEquals(1, r[0], 1e-12);
        assertEquals(0, r[1], 1e-12);
    }

    @Test
    public void robotFacingTheDriverDrivesBackward() {
        // RED robot turned to face the driver (heading pi): stick away from the driver = robot BACKWARD
        double[] r = DriveMath.fieldToRobot(1, 0, Math.PI, RED_FWD);
        assertEquals(-1, r[0], 1e-12);
        assertEquals(0, r[1], 1e-12);
    }

    @Test
    public void robotTurnedLeftSlidesRight() {
        // robot turned 90 deg CCW (its front points to the driver's left): stick away = robot slides RIGHT
        double[] r = DriveMath.fieldToRobot(1, 0, Math.PI / 2, RED_FWD);
        assertEquals(0, r[0], 1e-12);
        assertEquals(-1, r[1], 1e-12);
        // stick left = robot forward
        double[] l = DriveMath.fieldToRobot(0, 1, Math.PI / 2, RED_FWD);
        assertEquals(1, l[0], 1e-12);
        assertEquals(0, l[1], 1e-12);
    }

    @Test
    public void blueDriverLooksTheOtherWay() {
        // the same field heading 0 faces the BLUE driver: stick away from the BLUE driver = robot backward
        double[] r = DriveMath.fieldToRobot(1, 0, 0, BLUE_FWD);
        assertEquals(-1, r[0], 1e-12);
        double[] b = DriveMath.fieldToRobot(1, 0, BLUE_FWD, BLUE_FWD);
        assertEquals(1, b[0], 1e-12);
    }

    @Test
    public void robotCentricAndNanHeadingIgnoreTheHeading() {
        double[] robot = DriveMath.drive(0, -1, 0, false, Math.PI, RED_FWD, false, cfg);
        double[] nan = DriveMath.drive(0, -1, 0, true, Double.NaN, RED_FWD, false, cfg);
        double[] fwd = MecanumMix.mix(1, 0, 0);
        assertArrayEquals(fwd, robot, 1e-12);
        assertArrayEquals(fwd, nan, 1e-12);
        for (double p : nan) {
            assertEquals(false, Double.isNaN(p));
        }
    }

    @Test
    public void slowModeAndDeadband() {
        double[] slow = DriveMath.drive(0, -1, 0, false, 0, RED_FWD, true, cfg);
        assertEquals(cfg.slowScale, slow[MecanumMix.FL], 1e-12);
        double[] none = DriveMath.drive(0.03, -0.04, 0.02, true, 0, RED_FWD, false, cfg);
        assertArrayEquals(new double[]{0, 0, 0, 0}, none, 1e-12);
        assertEquals(0, DriveMath.deadband(Double.NaN, 0.05), 0);
        assertEquals(1, DriveMath.deadband(1, 0.05), 1e-12);
    }

    @Test
    public void fieldCentricStickRightSlidesRightWhenFacingAway() {
        double[] p = DriveMath.drive(1, 0, 0, true, RED_FWD, RED_FWD, false, cfg);
        assertArrayEquals(MecanumMix.mix(0, -1, 0), p, 1e-12);
    }
}
