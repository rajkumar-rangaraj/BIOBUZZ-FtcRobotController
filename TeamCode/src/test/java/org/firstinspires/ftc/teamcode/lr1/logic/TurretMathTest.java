package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

public class TurretMathTest {
    private static final double E = 1e-9;

    @Test
    public void ticksPerDegreeFromTheKit() {
        assertEquals(2.937, TurretMath.TICKS_PER_DEG, 0.001);        // 384.5 x 2.75 / 360
    }

    @Test
    public void zeroOnTheMarkIs180AndRoundTrips() {
        assertEquals(180.0, TurretMath.ticksToDeg(0), E);
        assertEquals(190.0, TurretMath.ticksToDeg(10 * TurretMath.TICKS_PER_DEG), 1e-6);
        for (double d = 10; d <= 350; d += 17) {
            assertEquals(d, TurretMath.ticksToDeg(TurretMath.degToTicks(d)), 1e-9);
        }
    }

    @Test
    public void legalTargetWrapsAndClampsIntoTheSoftLimits() {
        assertEquals(90.0, TurretMath.legalTarget(90), E);
        assertEquals(270.0, TurretMath.legalTarget(-90), E);
        assertEquals(90.0, TurretMath.legalTarget(450), E);
        assertEquals(10.0, TurretMath.legalTarget(5), E);              // dead zone near forward -> nearer limit
        assertEquals(350.0, TurretMath.legalTarget(-5), E);
        assertEquals(350.0, TurretMath.legalTarget(355), E);
        assertEquals(10.0, TurretMath.legalTarget(0), E);
        for (double w = -720; w <= 720; w += 7.3) {
            double t = TurretMath.legalTarget(w);
            assertTrue(t >= 10 && t <= 350);
        }
    }

    @Test
    public void powerCapsEverywhereAndSlowZoneNearLimits() {
        assertEquals(0.35, TurretMath.limitPower(180, 1.0, 0), E);
        assertEquals(-0.35, TurretMath.limitPower(180, -1.0, 0), E);
        assertEquals(0.15, TurretMath.limitPower(340, 1.0, 0), E);     // within 25 deg of 350
        assertEquals(-0.15, TurretMath.limitPower(20, -1.0, 0), E);
        assertEquals(0.15, TurretMath.limitPower(20, 1.0, 0), E);      // slow zone both ways
        assertTrue(TurretMath.inSlowZone(34.9));
        assertFalse(TurretMath.inSlowZone(35.1));
    }

    @Test
    public void neverOutwardAtOrPastALimitButInwardIsAllowed() {
        assertEquals(0.0, TurretMath.limitPower(350, 0.1, 0), E);
        assertEquals(0.0, TurretMath.limitPower(355, 0.3, 0), E);
        assertEquals(-0.1, TurretMath.limitPower(355, -0.1, 0), E);
        assertEquals(0.0, TurretMath.limitPower(10, -0.1, 0), E);
        assertEquals(0.1, TurretMath.limitPower(8, 0.1, 0), E);
        assertEquals(0.0, TurretMath.limitPower(Double.NaN, 0.1, 0), E);
    }

    @Test
    public void overSpeedScalesThePowerDown() {
        assertEquals(0.35 * 300 / 600, TurretMath.limitPower(180, 1.0, 600), E);
        assertEquals(0.15 * 90 / 180, TurretMath.limitPower(340, 1.0, 180), E);
        assertEquals(0.35, TurretMath.limitPower(180, 1.0, -600), E);  // braking against the motion: not scaled
    }

    @Test
    public void aimPointsAtTheTarget() {
        // robot at origin facing +x: target straight ahead = 0 (then legalised to 10), behind = 180, left = 90
        assertEquals(0.0, TurretMath.aimDeg(0, 0, 0, 10, 0), 1e-9);
        assertEquals(180.0, TurretMath.aimDeg(0, 0, 0, -10, 0), 1e-9);
        assertEquals(90.0, TurretMath.aimDeg(0, 0, 0, 0, 10), 1e-9);
        assertEquals(270.0, TurretMath.aimDeg(0, 0, 0, 0, -10), 1e-9);
        // robot facing +y: a target at +x is to its right = 270
        assertEquals(270.0, TurretMath.aimDeg(0, 0, Math.PI / 2, 10, 0), 1e-9);
    }

    @Test
    public void seekMovesTowardTheLegalTarget() {
        assertTrue(TurretMath.seekPower(180, 200, 0.02) > 0);
        assertTrue(TurretMath.seekPower(180, 160, 0.02) < 0);
        assertEquals((10 - 30) * 0.02, TurretMath.seekPower(30, 0, 0.02), E);   // 0 is illegal -> 10
    }

    @Test
    public void loadRangeIsAroundTheRear() {
        assertTrue(TurretMath.inLoadRange(LR1Config.TURRET_MARK_DEG));
        assertTrue(TurretMath.inLoadRange(90));
        assertFalse(TurretMath.inLoadRange(89));
        assertFalse(TurretMath.inLoadRange(300));
    }

    @Test
    public void guardEncoderFault() {
        TurretGuard g = new TurretGuard();
        assertEquals(0.3, g.update(0.00, 0.3, 0, 0.5, 180), E);
        assertEquals(0.3, g.update(0.05, 0.3, 1, 0.5, 180), E);
        assertEquals(0.0, g.update(0.11, 0.3, 1, 0.5, 180), E);
        assertEquals(TurretGuard.Fault.ENCODER, g.fault());
        assertEquals(0.0, g.update(0.2, 0.1, 50, 0.5, 180), E);        // latched
        g.reset();
        assertEquals(0.1, g.update(0.3, 0.1, 50, 0.5, 180), E);
    }

    @Test
    public void guardEncoderOkWhenMoving() {
        TurretGuard g = new TurretGuard();
        for (int i = 0; i < 50; i++) {
            assertEquals(0.3, g.update(i * 0.02, 0.3, i * 5, 0.5, 180), E);
        }
        assertFalse(g.faulted());
    }

    @Test
    public void guardCurrentOnlyInTheSlowZone() {
        TurretGuard g = new TurretGuard();
        for (int i = 0; i < 20; i++) {
            g.update(i * 0.02, 0.1, i * 10, 3.0, 180);                 // high current mid-range: no fault
        }
        assertFalse(g.faulted());
        g.update(1.00, 0.1, 300, 2.5, 340);
        g.update(1.06, 0.1, 310, 2.5, 341);
        assertFalse(g.faulted());
        g.update(1.11, 0.1, 320, 2.5, 342);
        assertEquals(TurretGuard.Fault.CURRENT, g.fault());
    }

    @Test
    public void guardPastTheLimit() {
        TurretGuard g = new TurretGuard();
        assertEquals(0.0, g.update(0, 0.0, 0, 0, 356), E);
        assertEquals(TurretGuard.Fault.LIMIT, g.fault());
    }
}
