package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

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

    @Test
    public void dpadTranslationIsCappedAt85PercentAndTheTurnIsAddedWithinOne() {
        double[] f = DriveMath.dpad(1, 0, 0, 1, false, Double.NaN, Double.NaN);
        assertArrayEquals(new double[]{0.85, 0.85, 0.85, 0.85}, f, 1e-12);
        double[] diag = DriveMath.dpad(1, 1, 0, 1, false, 0, 0);           // fastest wheel 0.85, not 1.7
        assertArrayEquals(new double[]{0, 0.85, 0.85, 0}, diag, 1e-12);
        double[] turn = DriveMath.dpad(1, 0, 0.5, 1, false, 0, 0);        // 0.85 +- 0.5 -> scaled to <= 1
        assertArrayEquals(new double[]{0.35 / 1.35, 1, 0.35 / 1.35, 1}, turn, 1e-12);
        double[] half = DriveMath.dpad(1, 0, 0, 0.5, false, 0, 0);        // the release ramp halfway
        assertArrayEquals(new double[]{0.425, 0.425, 0.425, 0.425}, half, 1e-12);
        double[] only = DriveMath.dpad(0, 0, 0.3, 1, false, 0, 0);       // up + down: just the turn
        assertArrayEquals(MecanumMix.mix(0, 0, 0.3), only, 1e-12);
        // field-centric: RED robot facing +y, "up" = away from the driver = the robot's right
        double[] fc = DriveMath.dpad(1, 0, 0, 1, true, Math.PI / 2, RED_FWD);
        assertArrayEquals(new double[]{0.85, -0.85, -0.85, 0.85}, fc, 1e-12);
    }

    @Test
    public void dpadReleaseRampsToZeroTheLeftStickTakesOverAndStopIsImmediate() {
        DpadDrive d = new DpadDrive();
        assertEquals(1, d.update(0, true, false, false, false, true, false), 0);
        assertEquals("release loop: still full", 1, d.update(0.02, false, false, false, false, false, false), 1e-12);
        assertEquals(0.5, d.update(0.02 + DpadDrive.DPAD_STOP_S / 2, false, false, false, false, false, false), 1e-9);
        assertTrue(d.ramping());
        assertEquals(0, d.update(0.02 + DpadDrive.DPAD_STOP_S, false, false, false, false, false, false), 1e-9);
        assertFalse(d.engaged());
        d.update(1, false, false, true, false, true, false);
        d.update(1.02, false, false, false, false, false, false);
        assertEquals("left stick takes over", 0, d.update(1.04, false, false, false, false, false, true), 0);
        d.update(2, true, false, false, false, true, false);
        d.stop();
        assertFalse(d.engaged());
        assertEquals("held after a stop: nothing", 0, d.update(2.02, true, false, false, false, true, false), 0);
        assertEquals("no ramp either", 0, d.update(2.04, false, false, false, false, false, false), 0);
        assertEquals("a fresh press drives", 1, d.update(2.06, true, false, false, false, true, false), 0);
    }

    @Test
    public void aStopLastsUntilAPhysicalReleaseNotAMaskAndWinsOverANewPress() {
        DpadDrive d = new DpadDrive();
        d.update(0, true, false, false, false, true, false);
        d.stop();                                            // START pressed: masked, still physically held
        assertEquals(0, d.update(0.02, false, false, false, false, true, false), 0);
        assertEquals("START released, D-pad still held: nothing", 0, d.update(0.04, true, false, false, false, true,
                false), 0);
        assertEquals(0, d.update(0.06, false, false, false, false, false, false), 0);
        assertEquals("after a physical release a press drives", 1, d.update(0.08, true, false, false, false, true,
                false), 0);
        DpadDrive b = new DpadDrive();
        b.stop();                                            // B and a D-pad direction in the SAME loop
        assertEquals(0, b.update(0, false, false, true, false, true, false), 0);
        assertFalse(b.engaged());
        assertEquals(0, b.update(0.02, false, false, true, false, true, false), 0);
    }
}
