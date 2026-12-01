package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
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
    public void overSpeedTowardTheMotionGivesZeroPowerAndBrakingIsNeverReduced() {
        assertEquals(0.35, TurretMath.limitPower(180, 1.0, 300), E);           // at the cap: full power
        assertEquals(0.0, TurretMath.limitPower(180, 1.0, 330), E);            // above the cap: 0, BRAKE slows it
        assertEquals(0.0, TurretMath.limitPower(340, 1.0, 100), E);            // slow zone 100 > 90 (was 0.083)
        assertEquals(0.15, TurretMath.limitPower(340, 1.0, 85), E);
        assertEquals(0.35, TurretMath.limitPower(180, 1.0, -600), E);          // braking against the motion
        assertEquals(-0.15, TurretMath.limitPower(340, -1.0, 400), E);
    }

    @Test
    public void speedCapRampsDownBeforeTheSlowZoneOnlyWhenMovingOutward() {
        assertEquals(300.0, TurretMath.speedCapDegS(180, 1), E);
        assertEquals(300.0, TurretMath.speedCapDegS(305, 1), E);               // 45 deg from 350: 25 + 20
        assertEquals(90.0 + 210.0 * 5 / 20, TurretMath.speedCapDegS(320, 1), E);
        assertEquals(300.0, TurretMath.speedCapDegS(320, -1), E);              // moving away from the limit
        assertEquals(90.0, TurretMath.speedCapDegS(330, -1), E);               // inside the slow zone
        assertEquals(90.0 + 210.0 * 5 / 20, TurretMath.speedCapDegS(40, -1), E);
        assertEquals(0.0, TurretMath.limitPower(320, 0.35, 150), E);           // 150 > 142.5 near the limit
        assertEquals(-0.35, TurretMath.limitPower(320, -0.35, -250), E);       // inward: not limited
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
    public void seekHasADeadbandAndAFrictionFloor() {
        assertEquals(0.0, TurretMath.seekPower(180, 181.4, 0.01), E);
        assertEquals(0.0, TurretMath.seekPower(180, 178.6, 0.01), E);
        assertEquals(LR1Config.TURRET_MIN_POWER, TurretMath.seekPower(180, 183, 0.01), E);   // 0.03 -> floor
        assertEquals(-LR1Config.TURRET_MIN_POWER, TurretMath.seekPower(180, 175, 0.01), E);
        assertEquals(0.15, TurretMath.minPowerP(40, 0.01, 0.15), E);                          // ceiling
    }

    /** a healthy turret that friction holds just short of the target: seek gives 0 there, so no TURRET ENC fault */
    @Test
    public void healthyTurretStuckByFrictionNearTheTargetNeverFaults() {
        TurretGuard g = new TurretGuard();
        double deg = 180.0, target = 181.2, ticks = 0;
        for (double t = 0; t < 5; t += 0.02) {
            double p = TurretMath.limitPower(deg, TurretMath.seekPower(deg, target, 0.01), 0);
            g.update(t, p, ticks, Double.NaN, deg);                         // friction: never moves
        }
        assertFalse(g.faulted());
        // a powered turret slowed by the speed cap (power below the floor) is not watched either
        TurretGuard h = new TurretGuard();
        for (double t = 0; t < 5; t += 0.02) {
            h.update(t, 0.08, 0, Double.NaN, 180);
        }
        assertFalse(h.faulted());
    }

    @Test
    public void frozenEncoderAtTheMinimumSeekPowerStillFaults() {
        TurretGuard g = new TurretGuard();
        double deg = 180.0;
        double t = 0;
        while (t < 1 && !g.faulted()) {
            double p = TurretMath.limitPower(deg, TurretMath.seekPower(deg, 185, 0.01), 0);
            assertEquals(LR1Config.TURRET_MIN_POWER, p, E);
            g.update(t, p, 0, Double.NaN, deg);                             // encoder unplugged
            t += 0.02;
        }
        assertEquals(TurretGuard.Fault.ENCODER, g.fault());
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
        assertEquals(0.3, g.update(0.20, 0.3, 1, 0.5, 180), E);
        assertEquals(0.3, g.update(0.38, 0.3, 1, 0.5, 180), E);       // 0.25 s + 0.15 s start-up allowance
        assertEquals(0.0, g.update(0.41, 0.3, 1, 0.5, 180), E);
        assertEquals(TurretGuard.Fault.ENCODER, g.fault());
        assertEquals(0.0, g.update(0.5, 0.15, 50, 0.5, 180), E);       // latched
        g.reset();
        assertEquals(0.15, g.update(0.6, 0.15, 50, 0.5, 180), E);
    }

    /** every deliberate power (>= TURRET_MIN_POWER: seek floor, slow zone, component test) is watched */
    @Test
    public void guardEncoderFaultAtSlowZoneAndTestPowers() {
        for (double p : new double[]{LR1Config.TURRET_SLOW_POWER, LR1Config.TEST_TURRET_POWER,
                LR1Config.TURRET_MIN_POWER, -LR1Config.TURRET_MIN_POWER}) {
            TurretGuard g = new TurretGuard();
            double t = 0;
            while (t < 0.6 && !g.faulted()) {
                g.update(t, p, 0, Double.NaN, 340);
                t += 0.02;
            }
            assertEquals("power " + p, TurretGuard.Fault.ENCODER, g.fault());
            assertTrue("power " + p + " faulted after " + t, t <= 0.44);
        }
    }

    @Test
    public void guardEncoderStallAfterMovingNeedsNoStartUpAllowance() {
        TurretGuard g = new TurretGuard();
        double t = 0;
        for (int i = 0; i < 20; i++, t += 0.02) {
            g.update(t, 0.15, i * 3, Double.NaN, 180);                  // moving
        }
        double stuckAt = t;
        while (!g.faulted() && t < 2) {
            g.update(t, 0.15, 57, Double.NaN, 180);
            t += 0.02;
        }
        assertTrue(g.faulted());
        assertTrue(t - stuckAt <= 0.30);
    }

    @Test
    public void guardIgnoresTinyHoldPowers() {
        TurretGuard g = new TurretGuard();
        for (int i = 0; i < 100; i++) {
            g.update(i * 0.02, 0.04, 0, Double.NaN, 180);
        }
        assertFalse(g.faulted());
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
    public void guardCurrentAtEveryAngleFasterInTheSlowZone() {
        TurretGuard g = new TurretGuard();
        for (int i = 0; i < 10; i++) {
            g.update(i * 0.02, 0.1, i * 10, 3.0, 180);                 // mid-range: a 0.18 s transient is allowed
        }
        assertFalse(g.faulted());
        for (int i = 10; i < 20; i++) {
            g.update(i * 0.02, 0.1, i * 10, 3.0, 180);                 // but not 0.25 s of it (review 1 Dec)
        }
        assertEquals(TurretGuard.Fault.CURRENT, g.fault());
        TurretGuard s = new TurretGuard();
        s.update(1.00, 0.1, 300, 2.5, 340);
        s.update(1.06, 0.1, 310, 2.5, 341);
        assertFalse(s.faulted());
        s.update(1.11, 0.1, 320, 2.5, 342);
        assertEquals("slow zone: 0.1 s", TurretGuard.Fault.CURRENT, s.fault());
        TurretGuard n = new TurretGuard();
        n.update(2.00, 0.1, 0, 2.5, 340);
        n.update(2.05, 0.1, 5, Double.NaN, 340);                     // not read: the timer keeps running
        n.update(2.11, 0.1, 10, 2.5, 340);
        assertEquals(TurretGuard.Fault.CURRENT, n.fault());
    }

    @Test
    public void guardEncoderJumpLosesTheZero() {
        TurretGuard g = new TurretGuard();
        g.update(0.00, 0.0, 0, Double.NaN, 180);
        g.update(0.02, 0.0, 10, Double.NaN, 183);
        assertFalse(g.faulted());
        g.update(0.04, 0.0, 10 - 300, Double.NaN, 80);              // 100 deg in 20 ms: a reset / bad read
        assertEquals(TurretGuard.Fault.JUMP, g.fault());
    }

    @Test
    public void turretZeroIsCarriedOnlyWhenTheEncoderDidNotMove() {
        TurretZeroMemory.invalidate();
        assertFalse(TurretZeroMemory.carryOver(0));                  // new power cycle: no zero
        TurretZeroMemory.zeroed();
        TurretZeroMemory.remember(120);
        assertTrue("AUTO -> TeleOp, encoder where AUTO left it", TurretZeroMemory.carryOver(125));
        TurretZeroMemory.remember(125);
        assertFalse("encoder reset / turned while unpowered", TurretZeroMemory.carryOver(0));
        assertFalse("once broken it stays broken", TurretZeroMemory.carryOver(125));
        TurretZeroMemory.invalidate();
    }

    @Test
    public void carryToleranceIsFiveDegreesAndTheDifferenceIsReported() {
        double tpd = TurretMath.TICKS_PER_DEG;
        TurretZeroMemory.zeroed();
        TurretZeroMemory.remember(100);
        assertTrue("coasted 4.5 deg after the last loop: still carried", TurretZeroMemory.carryOver(100 + 4.5 * tpd));
        assertEquals(4.5, TurretZeroMemory.lastCarryDiffDeg(), 1e-9);
        TurretZeroMemory.remember(100);
        assertFalse(TurretZeroMemory.carryOver(100 - 5.5 * tpd));
        assertEquals(-5.5, TurretZeroMemory.lastCarryDiffDeg(), 1e-9);
        TurretZeroMemory.invalidate();
    }

    @Test
    public void holdToConfirmNeedsTheFullHoldAndARelease() {
        HoldToConfirm h = new HoldToConfirm(1.0);
        assertFalse(h.update(0.0, true, true));                       // held from before: needs a release
        assertFalse(h.update(2.0, true, true));
        assertFalse(h.update(2.1, false, true));
        assertFalse(h.update(2.2, true, true));
        assertFalse(h.update(2.9, true, false));                      // not allowed: restarts
        assertFalse(h.update(3.5, true, true));
        assertTrue(h.update(4.5, true, true));
        assertFalse("once per hold", h.update(6.0, true, true));
    }

    @Test
    public void guardPastTheLimit() {
        TurretGuard g = new TurretGuard();
        assertEquals(0.0, g.update(0, 0.0, 0, 0, 356), E);
        assertEquals(TurretGuard.Fault.LIMIT, g.fault());
    }

    @Test
    public void aCountResetDuringALatchedCurrentFaultBecomesJumpAndBMayNotClearIt() {
        TurretGuard g = new TurretGuard();
        double tpd = TurretMath.TICKS_PER_DEG;
        for (int i = 0; i < 20; i++) {
            g.update(i * 0.02, 0.2, (120 + i * 0.01) * tpd, 3.0, 120);   // stall at 120 deg
        }
        assertEquals(TurretGuard.Fault.CURRENT, g.fault());
        assertEquals(0.0, g.update(0.42, 0.2, 0, 0.3, 0), E);           // hub reset: count back to 0
        assertEquals(TurretGuard.Fault.JUMP, g.fault());
        assertNotNull(new TurretFaultClear().refusal(g.fault(), true));
    }
}
