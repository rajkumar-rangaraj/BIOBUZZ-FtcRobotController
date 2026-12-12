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
    public void zeroOnTheMarkIs0AndRoundTripsThroughZero() {
        // 13 Dec: HOME = FRONT - the alignment mark is 0 = shooter straight over the intake; signed, never wrapped
        assertEquals(0.0, TurretMath.MARK_DEG, E);
        assertEquals(0.0, TurretMath.ticksToDeg(0), E);
        assertEquals(10.0, TurretMath.ticksToDeg(10 * TurretMath.TICKS_PER_DEG), 1e-6);
        assertEquals(-10.0, TurretMath.ticksToDeg(-10 * TurretMath.TICKS_PER_DEG), 1e-6);
        for (double d = -90; d <= 90; d += 17) {
            assertEquals(d, TurretMath.ticksToDeg(TurretMath.degToTicks(d)), 1e-9);
        }
    }

    @Test
    public void theRangeIsCentreAndHalfRangeAroundTheFront() {
        assertEquals(-90.0, TurretMath.MIN_DEG, E);
        assertEquals(90.0, TurretMath.MAX_DEG, E);
        // ONE constant (TURRET_HALF_RANGE_DEG) widens it later
        assertEquals(LR1Config.TURRET_CENTER_DEG - LR1Config.TURRET_HALF_RANGE_DEG, TurretMath.MIN_DEG, E);
        assertEquals(LR1Config.TURRET_CENTER_DEG + LR1Config.TURRET_HALF_RANGE_DEG, TurretMath.MAX_DEG, E);
        assertTrue(TurretMath.withinSoftLimits(TurretMath.MARK_DEG));
        assertEquals("-90..+90", TurretMath.rangeText());
        assertEquals(-10.0, TurretMath.toRange(350), E);
        assertEquals(170.0, TurretMath.toRange(-190), E);
        assertEquals(-180.0, TurretMath.toRange(180), E);                 // half-open window [-180, 180)
    }

    @Test
    public void legalTargetWrapsThroughZeroAndClampsIntoTheSoftLimits() {
        assertEquals(45.0, TurretMath.legalTarget(45), E);
        assertEquals(-45.0, TurretMath.legalTarget(-45), E);
        assertEquals(45.0, TurretMath.legalTarget(405), E);
        assertEquals(-45.0, TurretMath.legalTarget(315), E);           // 315 = 45 deg to the right of the front
        assertEquals(0.0, TurretMath.legalTarget(360), E);
        assertEquals(90.0, TurretMath.legalTarget(90), E);
        assertEquals(-90.0, TurretMath.legalTarget(-90), E);
        assertEquals(-90.0, TurretMath.legalTarget(270), E);
        assertEquals(90.0, TurretMath.legalTarget(135), E);             // behind-left -> nearer limit
        assertEquals(-90.0, TurretMath.legalTarget(-135), E);
        assertEquals(-90.0, TurretMath.legalTarget(225), E);
        assertEquals(-90.0, TurretMath.legalTarget(180), E);            // straight back: one fixed side
        for (double w = -720; w <= 720; w += 7.3) {
            double t = TurretMath.legalTarget(w);
            assertTrue(w + " -> " + t, t >= -90 && t <= 90);
            if (TurretMath.withinSoftLimits(TurretMath.toRange(w))) {
                assertEquals("same direction", 0.0, TurretMath.wrap180(t - w), 1e-9);
            }
        }
    }

    @Test
    public void powerCapsEverywhereAndSlowZonesNearBothLimits() {
        assertEquals(0.35, TurretMath.limitPower(0, 1.0, 0), E);
        assertEquals(-0.35, TurretMath.limitPower(0, -1.0, 0), E);
        assertEquals(0.15, TurretMath.limitPower(80, 1.0, 0), E);      // within 25 deg of +90
        assertEquals(-0.15, TurretMath.limitPower(-80, -1.0, 0), E);   // within 25 deg of -90
        assertEquals(0.15, TurretMath.limitPower(-80, 1.0, 0), E);     // slow zone both ways
        assertTrue(TurretMath.inSlowZone(65.1));
        assertFalse(TurretMath.inSlowZone(64.9));
        assertTrue(TurretMath.inSlowZone(-65.1));
        assertFalse(TurretMath.inSlowZone(-64.9));
        assertFalse("the front (HOME) is fast", TurretMath.inSlowZone(0));
    }

    @Test
    public void neverOutwardAtOrPastALimitButInwardIsAllowed() {
        assertEquals(0.0, TurretMath.limitPower(90, 0.1, 0), E);
        assertEquals(0.0, TurretMath.limitPower(95, 0.3, 0), E);
        assertEquals(-0.1, TurretMath.limitPower(95, -0.1, 0), E);
        assertEquals(0.0, TurretMath.limitPower(-90, -0.1, 0), E);
        assertEquals(0.1, TurretMath.limitPower(-92, 0.1, 0), E);
        assertEquals(0.0, TurretMath.limitPower(Double.NaN, 0.1, 0), E);
    }

    @Test
    public void overSpeedTowardTheMotionGivesZeroPowerAndBrakingIsNeverReduced() {
        assertEquals(0.35, TurretMath.limitPower(0, 1.0, 300), E);             // at the cap: full power
        assertEquals(0.0, TurretMath.limitPower(0, 1.0, 330), E);              // above the cap: 0, BRAKE slows it
        assertEquals(0.0, TurretMath.limitPower(80, 1.0, 100), E);             // slow zone 100 > 90
        assertEquals(0.15, TurretMath.limitPower(80, 1.0, 85), E);
        assertEquals(0.35, TurretMath.limitPower(0, 1.0, -600), E);            // braking against the motion
        assertEquals(-0.15, TurretMath.limitPower(80, -1.0, 400), E);
    }

    @Test
    public void speedCapRampsDownBeforeTheSlowZoneOnlyWhenMovingOutward() {
        assertEquals(300.0, TurretMath.speedCapDegS(0, 1), E);
        assertEquals(300.0, TurretMath.speedCapDegS(0, -1), E);
        assertEquals(300.0, TurretMath.speedCapDegS(45, 1), E);                // 45 deg from +90: 25 + 20
        assertEquals(90.0 + 210.0 * 5 / 20, TurretMath.speedCapDegS(60, 1), E);
        assertEquals(300.0, TurretMath.speedCapDegS(60, -1), E);               // moving away from the limit
        assertEquals(90.0, TurretMath.speedCapDegS(70, -1), E);                // inside the slow zone
        assertEquals(90.0 + 210.0 * 5 / 20, TurretMath.speedCapDegS(-60, -1), E);
        assertEquals(300.0, TurretMath.speedCapDegS(-60, 1), E);
        assertEquals(0.0, TurretMath.limitPower(60, 0.35, 150), E);            // 150 > 142.5 near the limit
        assertEquals(-0.35, TurretMath.limitPower(60, -0.35, -250), E);        // inward: not limited
    }

    @Test
    public void aimPointsAtTheTargetSigned() {
        // robot at origin facing +x: target straight ahead = 0 (HOME), behind = 180, left = +90, right = -90
        assertEquals(0.0, TurretMath.aimDeg(0, 0, 0, 10, 0), 1e-9);
        assertEquals(180.0, Math.abs(TurretMath.aimDeg(0, 0, 0, -10, 0)), 1e-9);
        assertEquals(90.0, TurretMath.aimDeg(0, 0, 0, 0, 10), 1e-9);
        assertEquals(-90.0, TurretMath.aimDeg(0, 0, 0, 0, -10), 1e-9);
        // robot facing +y: a target at +x is to its right = -90; heading any multiple of 2 pi
        assertEquals(-90.0, TurretMath.aimDeg(0, 0, Math.PI / 2, 10, 0), 1e-9);
        assertEquals(-90.0, TurretMath.aimDeg(0, 0, Math.PI / 2 + 4 * Math.PI, 10, 0), 1e-9);
        assertEquals(-30.0, TurretMath.aimDeg(0, 0, Math.toRadians(30), 10, 0), 1e-9);
    }

    @Test
    public void seekMovesTowardTheLegalTargetAcrossZero() {
        assertTrue(TurretMath.seekPower(0, 20, 0.02) > 0);
        assertTrue(TurretMath.seekPower(0, -20, 0.02) < 0);
        assertEquals(60 * 0.01, TurretMath.seekPower(-30, 30, 0.01), E);      // through 0, not round the back
        assertEquals(-60 * 0.01, TurretMath.seekPower(30, -30, 0.01), E);
        // an aim DIRECTION 350 = -10 goes through legalAim: the short way, via 0
        assertEquals(-20 * 0.01, TurretMath.seekPower(10, TurretMath.legalAim(350, 10), 0.01), E);
        // a POSITION target is clamped, never wrapped (review 13 Dec)
        assertEquals((90 - 10) * 0.01, TurretMath.seekPower(10, 350, 0.01), E);
        assertEquals((-90 + 60) * 0.02, TurretMath.seekPower(-60, -135, 0.02), E);  // illegal -> -90
        assertEquals((90 - 30) * 0.02, TurretMath.seekPower(30, 170, 0.02), E);     // behind-left -> +90
    }

    /** review 13 Dec: aim directions become positions from the CURRENT angle - with the later +-180 range too */
    @Test
    public void legalAimAtHalfRange180NeverSpinsForTheSameDirection() {
        double lo = -180, hi = 180;
        assertEquals("179 -> 180 holds", 180.0, TurretMath.legalAim(180, 179, lo, hi), E);
        assertEquals("-179 -> -180 holds", -180.0, TurretMath.legalAim(-180, -179, lo, hi), E);
        assertEquals(180.0, TurretMath.legalAim(-180, 179, lo, hi), E);           // the same direction, same side
        assertEquals(-180.0, TurretMath.legalAim(180, -179, lo, hi), E);
        // aim across the back: 190 is past the cable limit - the legal side (-170), the turret unwinds
        assertEquals(-170.0, TurretMath.legalAim(190, 170, lo, hi), E);
        assertEquals(170.0, TurretMath.legalAim(-190, -170, lo, hi), E);
        for (double cur = -180; cur <= 180; cur += 7.5) {
            for (double w = -400; w <= 400; w += 11.3) {
                double t = TurretMath.legalAim(w, cur, lo, hi);
                assertTrue(t >= lo && t <= hi);
                assertEquals("same direction", 0, TurretMath.wrap180(t - w), 1e-9);
                double near = cur + TurretMath.wrap180(w - cur);
                if (near >= lo && near <= hi) {
                    assertTrue(cur + " -> " + w + " = " + t, Math.abs(t - cur) <= 180 + 1e-9);
                }
            }
        }
    }

    @Test
    public void legalAimInsideTheShippedRangeAndWithoutAnAngle() {
        assertEquals(45.0, TurretMath.legalAim(45, 0), E);
        assertEquals(-45.0, TurretMath.legalAim(315, 30), E);
        assertEquals(90.0, TurretMath.legalAim(120, 80), E);                       // past the limit: its own side
        assertEquals(90.0, TurretMath.legalAim(-160, 80), E);                      // behind: no swing to -90
        assertEquals(-90.0, TurretMath.legalAim(160, -80), E);
        assertEquals(45.0, TurretMath.legalAim(45, Double.NaN), E);
        assertTrue(Double.isNaN(TurretMath.legalAim(Double.NaN, 0)));
    }

    /** a seek from one side to the other through the guarded power path: passes 0, stays inside, arrives */
    @Test
    public void aSeekFromMinus60ToPlus60PassesZeroInsideTheLimits() {
        double deg = -60, target = 60, vel = 0;
        boolean crossed = false;
        for (double t = 0; t < 3; t += 0.02) {
            double p = TurretMath.limitPower(deg, TurretMath.seekPower(deg, target, 0.01), vel);
            vel = p * 949.0;
            deg += vel * 0.02;
            crossed |= Math.abs(deg) < 5;
            assertTrue("inside the limits at " + deg, deg >= TurretMath.MIN_DEG && deg <= TurretMath.MAX_DEG);
        }
        assertTrue(crossed);
        assertEquals(target, deg, LR1Config.TURRET_DEADBAND_DEG + 0.5);
    }

    @Test
    public void seekHasADeadbandAndAFrictionFloor() {
        assertEquals(0.0, TurretMath.seekPower(0, 1.4, 0.01), E);
        assertEquals(0.0, TurretMath.seekPower(0, -1.4, 0.01), E);
        assertEquals(LR1Config.TURRET_MIN_POWER, TurretMath.seekPower(0, 3, 0.01), E);     // 0.03 -> floor
        assertEquals(-LR1Config.TURRET_MIN_POWER, TurretMath.seekPower(0, -5, 0.01), E);
        assertEquals(0.15, TurretMath.minPowerP(40, 0.01, 0.15), E);                        // ceiling
    }

    /** a healthy turret that friction holds just short of the target: seek gives 0 there, so no TURRET ENC fault */
    @Test
    public void healthyTurretStuckByFrictionNearTheTargetNeverFaults() {
        TurretGuard g = new TurretGuard();
        double deg = 0.0, target = 1.2, ticks = 0;
        for (double t = 0; t < 5; t += 0.02) {
            double p = TurretMath.limitPower(deg, TurretMath.seekPower(deg, target, 0.01), 0);
            g.update(t, p, ticks, Double.NaN, deg);                         // friction: never moves
        }
        assertFalse(g.faulted());
        // a powered turret slowed by the speed cap (power below the floor) is not watched either
        TurretGuard h = new TurretGuard();
        for (double t = 0; t < 5; t += 0.02) {
            h.update(t, 0.08, 0, Double.NaN, 0);
        }
        assertFalse(h.faulted());
    }

    @Test
    public void frozenEncoderAtTheMinimumSeekPowerStillFaults() {
        TurretGuard g = new TurretGuard();
        double deg = 0.0;
        double t = 0;
        while (t < 1 && !g.faulted()) {
            double p = TurretMath.limitPower(deg, TurretMath.seekPower(deg, 5, 0.01), 0);
            assertEquals(LR1Config.TURRET_MIN_POWER, p, E);
            g.update(t, p, 0, Double.NaN, deg);                             // encoder unplugged
            t += 0.02;
        }
        assertEquals(TurretGuard.Fault.ENCODER, g.fault());
    }

    /** 13 Dec: the LOAD RANGE is around the front (coach, 11 Dec: the front hand-off is tested) = the turret range */
    @Test
    public void theShippedLoadRangeIsTheFrontHalf() {
        assertTrue("HOME (the mark, front) loads", TurretMath.inLoadRange(TurretMath.MARK_DEG));
        assertTrue(TurretMath.inLoadRange(90));
        assertTrue(TurretMath.inLoadRange(-90));
        assertTrue(TurretMath.inLoadRange(360));
        assertFalse(TurretMath.inLoadRange(91));
        assertFalse(TurretMath.inLoadRange(-91));
        assertFalse(TurretMath.inLoadRange(180));
        for (double d = TurretMath.MIN_DEG; d <= TurretMath.MAX_DEG; d += 0.5) {
            assertTrue("the whole turret range loads: " + d, TurretMath.inLoadRange(d));
        }
        assertEquals("-90..90", TurretMath.loadRangeText());
        assertEquals(30.0, TurretMath.clampIntoLoadRange(30, 5), E);       // inside: unchanged
        assertEquals(85.0, TurretMath.clampIntoLoadRange(88, 5), E);       // 5 deg inside the edge
        assertEquals(-85.0, TurretMath.clampIntoLoadRange(-150, 5), E);
        assertTrue(Double.isNaN(TurretMath.clampIntoLoadRange(Double.NaN, 5)));
        // the old rear range 90..270 could only be touched at the +-90 limits
        assertEquals(90.0, TurretMath.clampIntoLoadRange(30, 5, 180, 90), E);
        assertFalse(TurretMath.inLoadRange(0, 180, 90));
    }

    /** the same math with a front load range (what the logic does if the coach approves a front hand-off) */
    @Test
    public void aFrontLoadRangeWorksThroughZero() {
        assertTrue(TurretMath.inLoadRange(0, 0, 60));
        assertTrue(TurretMath.inLoadRange(-60, 0, 60));
        assertTrue(TurretMath.inLoadRange(360, 0, 60));
        assertFalse(TurretMath.inLoadRange(61, 0, 60));
        assertEquals(30.0, TurretMath.clampIntoLoadRange(30, 5, 0, 60), E);    // inside: unchanged
        assertEquals(55.0, TurretMath.clampIntoLoadRange(80, 5, 0, 60), E);
        assertEquals(-55.0, TurretMath.clampIntoLoadRange(-80, 5, 0, 60), E);
        assertEquals(-55.0, TurretMath.clampIntoLoadRange(200, 5, 0, 60), E);  // 200 = -160: the minus side
        assertEquals("-60..60", TurretMath.loadRangeText(0, 60));
    }

    @Test
    public void guardEncoderFault() {
        TurretGuard g = new TurretGuard();
        assertEquals(0.3, g.update(0.00, 0.3, 0, 0.5, 0), E);
        assertEquals(0.3, g.update(0.20, 0.3, 1, 0.5, 0), E);
        assertEquals(0.3, g.update(0.38, 0.3, 1, 0.5, 0), E);         // 0.25 s + 0.15 s start-up allowance
        assertEquals(0.0, g.update(0.41, 0.3, 1, 0.5, 0), E);
        assertEquals(TurretGuard.Fault.ENCODER, g.fault());
        assertEquals(0.0, g.update(0.5, 0.15, 50, 0.5, 0), E);         // latched
        g.reset();
        assertEquals(0.15, g.update(0.6, 0.15, 50, 0.5, 0), E);
    }

    /** every deliberate power (>= TURRET_MIN_POWER: seek floor, slow zone, component test) is watched */
    @Test
    public void guardEncoderFaultAtSlowZoneAndTestPowers() {
        for (double p : new double[]{LR1Config.TURRET_SLOW_POWER, LR1Config.TEST_TURRET_POWER,
                LR1Config.TURRET_MIN_POWER, -LR1Config.TURRET_MIN_POWER}) {
            for (double at : new double[]{80, -80}) {
                TurretGuard g = new TurretGuard();
                double t = 0;
                while (t < 0.6 && !g.faulted()) {
                    g.update(t, p, 0, Double.NaN, at);
                    t += 0.02;
                }
                assertEquals("power " + p + " at " + at, TurretGuard.Fault.ENCODER, g.fault());
                assertTrue("power " + p + " faulted after " + t, t <= 0.44);
            }
        }
    }

    @Test
    public void guardEncoderStallAfterMovingNeedsNoStartUpAllowance() {
        TurretGuard g = new TurretGuard();
        double t = 0;
        for (int i = 0; i < 20; i++, t += 0.02) {
            g.update(t, 0.15, i * 3, Double.NaN, 0);                    // moving
        }
        double stuckAt = t;
        while (!g.faulted() && t < 2) {
            g.update(t, 0.15, 57, Double.NaN, 0);
            t += 0.02;
        }
        assertTrue(g.faulted());
        assertTrue(t - stuckAt <= 0.30);
    }

    @Test
    public void guardIgnoresTinyHoldPowers() {
        TurretGuard g = new TurretGuard();
        for (int i = 0; i < 100; i++) {
            g.update(i * 0.02, 0.04, 0, Double.NaN, 0);
        }
        assertFalse(g.faulted());
    }

    @Test
    public void guardEncoderOkWhenMovingThroughZero() {
        TurretGuard g = new TurretGuard();
        for (int i = 0; i < 50; i++) {
            double ticks = -100 + i * 5;                                  // -34 .. +49 deg: through the mark
            assertEquals(0.3, g.update(i * 0.02, 0.3, ticks, 0.5, TurretMath.ticksToDeg(ticks)), E);
        }
        assertFalse(g.faulted());
    }

    @Test
    public void guardCurrentAtEveryAngleFasterInTheSlowZone() {
        TurretGuard g = new TurretGuard();
        for (int i = 0; i < 10; i++) {
            g.update(i * 0.02, 0.1, i * 10, 3.0, 0);                   // mid-range: a 0.18 s transient is allowed
        }
        assertFalse(g.faulted());
        for (int i = 10; i < 20; i++) {
            g.update(i * 0.02, 0.1, i * 10, 3.0, 0);                   // but not 0.25 s of it (review 1 Dec)
        }
        assertEquals(TurretGuard.Fault.CURRENT, g.fault());
        for (double base : new double[]{80, -80}) {
            TurretGuard s = new TurretGuard();
            s.update(1.00, 0.1, 300, 2.5, base);
            s.update(1.06, 0.1, 310, 2.5, base + 1);
            assertFalse(s.faulted());
            s.update(1.11, 0.1, 320, 2.5, base + 2);
            assertEquals("slow zone: 0.1 s at " + base, TurretGuard.Fault.CURRENT, s.fault());
        }
        TurretGuard n = new TurretGuard();
        n.update(2.00, 0.1, 0, 2.5, 80);
        n.update(2.05, 0.1, 5, Double.NaN, 80);                      // not read: the timer keeps running
        n.update(2.11, 0.1, 10, 2.5, 80);
        assertEquals(TurretGuard.Fault.CURRENT, n.fault());
    }

    @Test
    public void guardEncoderJumpLosesTheZero() {
        TurretGuard g = new TurretGuard();
        g.update(0.00, 0.0, 0, Double.NaN, 0);
        g.update(0.02, 0.0, 10, Double.NaN, 3);
        assertFalse(g.faulted());
        g.update(0.04, 0.0, 10 - 300, Double.NaN, -100);            // 100 deg in 20 ms: a reset / bad read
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

    /** 13 Dec: the turret can end AUTO on either side of the mark (negative ticks) - carried the same way */
    @Test
    public void aZeroIsCarriedOnTheNegativeSideOfTheMarkToo() {
        double tpd = TurretMath.TICKS_PER_DEG;
        TurretZeroMemory.zeroed();
        TurretZeroMemory.remember(-40 * tpd);
        assertTrue(TurretZeroMemory.carryOver(-38 * tpd));
        assertEquals(-38.0, TurretMath.ticksToDeg(-38 * tpd), 1e-9);
        TurretZeroMemory.remember(-38 * tpd);
        assertFalse("a turret turned back through the mark while unpowered", TurretZeroMemory.carryOver(38 * tpd));
        TurretZeroMemory.invalidate();
    }

    /** review 13 Dec: the INIT check uses the carry rule without consuming / breaking the zero */
    @Test
    public void wouldCarryIsTheCarryRuleWithoutSideEffects() {
        double tpd = TurretMath.TICKS_PER_DEG;
        TurretZeroMemory.zeroed();
        TurretZeroMemory.remember(100);
        assertTrue(TurretZeroMemory.wouldCarry(100 + 4.5 * tpd));
        assertFalse("bumped 20 deg after AUTO", TurretZeroMemory.wouldCarry(100 + 20 * tpd));
        assertTrue("nothing invalidated", TurretZeroMemory.valid());
        assertTrue("same answer as PLAY's carryOver", TurretZeroMemory.carryOver(100 + 4.5 * tpd));
        TurretZeroMemory.invalidate();
        assertFalse(TurretZeroMemory.wouldCarry(0));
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
    public void guardPastTheLimitBothSides() {
        TurretGuard g = new TurretGuard();
        assertEquals(0.0, g.update(0, 0.0, 0, 0, 96), E);              // OVERRUN 5 deg past +90
        assertEquals(TurretGuard.Fault.LIMIT, g.fault());
        TurretGuard m = new TurretGuard();
        assertEquals(0.0, m.update(0, 0.0, 0, 0, -96), E);
        assertEquals(TurretGuard.Fault.LIMIT, m.fault());
        TurretGuard ok = new TurretGuard();
        ok.update(0, 0.0, 0, 0, 94);                                   // inside the overrun: no fault
        ok.update(0.02, 0.0, 0, 0, -94);
        assertFalse(ok.faulted());
    }

    @Test
    public void aCountResetDuringALatchedCurrentFaultBecomesJumpAndBMayNotClearIt() {
        TurretGuard g = new TurretGuard();
        double tpd = TurretMath.TICKS_PER_DEG;
        for (int i = 0; i < 20; i++) {
            g.update(i * 0.02, 0.2, (60 + i * 0.01) * tpd, 3.0, 60);     // stall at 60 deg
        }
        assertEquals(TurretGuard.Fault.CURRENT, g.fault());
        assertEquals(0.0, g.update(0.42, 0.2, 0, 0.3, 0), E);           // hub reset: count back to 0
        assertEquals(TurretGuard.Fault.JUMP, g.fault());
        assertNotNull(new TurretFaultClear().refusal(g.fault(), true));
    }
}