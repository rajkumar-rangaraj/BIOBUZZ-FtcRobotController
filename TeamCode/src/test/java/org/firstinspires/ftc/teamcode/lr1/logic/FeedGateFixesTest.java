package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** review 1 Dec fixes: credible dips, NaN readiness, gentle G407 count lowering, D-pad with a pending check */
public class FeedGateFixesTest {
    @Test
    public void dipIsThreePercentBelowTheMeanOfTheLastTenthOfASecond() {
        DipDetector d = new DipDetector();
        assertFalse(d.update(0.00, 2600, true));
        assertFalse(d.update(0.02, 2590, true));
        assertFalse("2.5 % below the mean is no ball", d.update(0.04, 2533, true));
        assertTrue(d.update(0.06, 2490, true));            // 3.7 % below the mean 2574
        assertFalse("one dip per ball", d.update(0.08, 2450, true));
        assertFalse(d.update(0.30, 2600, true));            // recovered: re-armed
        assertTrue(d.update(0.32, 2500, true));
    }

    @Test
    public void dipNeedsTheKickerAndFiniteReadings() {
        DipDetector d = new DipDetector();
        d.update(0.00, 2600, false);
        assertFalse("no kick, no ball", d.update(0.02, 2400, false));
        DipDetector n = new DipDetector();
        n.update(0.00, 2600, true);
        assertFalse(n.update(0.02, Double.NaN, true));
        assertFalse(n.update(0.04, 2600, true));
        DipDetector late = new DipDetector();
        late.update(0.00, 2600, true);
        assertTrue("the feed stopped at 1.5 %, the dip comes a loop later", late.update(0.04, 2500, false));
        DipDetector old = new DipDetector();
        old.update(0.00, 2600, true);
        assertFalse("a reading older than 0.1 s is no reference", old.update(0.50, 2500, true));
    }

    @Test
    public void readyGateRejectsNanAndAllowsOneEncoderCount() {
        ReadyGate g = new ReadyGate();
        g.tolFrac = 0.015;
        g.tolAbs = 60.0 / 28.0;
        g.holdS = 0.06;
        g.update(0.00, 2600, 2600);
        assertFalse(g.update(0.10, Double.NaN, 2600));
        assertFalse("NaN restarted the hold", g.update(0.12, 2600, 2600));
        assertTrue(g.update(0.20, 2600 * 1.015 + 2.0, 2600));
        assertFalse(g.update(0.22, 2600 * 1.015 + 2.3, 2600));
        assertFalse(g.update(0.30, 2600, Double.NaN));
    }

    @Test
    public void aConfirmedLowStallReadingLowersHeldOnlyAfterARecheck() {
        G407Counter c = new G407Counter();
        c.setHeld(3);
        c.onPackReading(1.0, 1);                            // not a stall reading: never lowers
        assertEquals(3, c.held());
        c.setHeld(3);
        c.onPackReading(2.0, 1, true);                      // first low stall: stop + recheck
        assertEquals(3, c.held());
        assertTrue(c.packCheckWanted());
        assertEquals(0.0, c.rollerPower(2.0, true), 1e-9);
        c.onPackReading(2.5, 1, true);                      // the recheck agrees
        assertEquals(1, c.held());
        assertTrue(c.packAgrees());
        c.onPackReading(3.0, 0, true);
        c.onCountEdge(3.1);                                 // something happened in between: start again
        c.onPackReading(3.5, 0, true);
        assertEquals(2, c.held());
    }

    @Test
    public void dpadCountFixDoesNotRestartTheRollersWhileACheckIsPending() {
        G407Counter c = new G407Counter();
        c.onGrip(1.0, 1);
        assertTrue(c.packCheckWanted());
        c.setHeld(0);
        assertEquals(0.0, c.rollerPower(1.1, true), 1e-9);
        c.onPackReading(1.2, 0);
        assertEquals(0.8, c.rollerPower(1.3, true), 1e-9);
    }

    // ---- review 2 Dec ----

    @Test
    public void readyBandIncludesOneEncoderCountOfAFiftyMsWindow() {
        assertEquals(42.857, org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.SHOOTER_READY_TOL_ABS_RPM, 0.01);
        assertTrue(ReadyGate.shooterInBand(2600 + 39 + 42, 2600));
        assertFalse(ReadyGate.shooterInBand(2600 + 39 + 44, 2600));
        assertFalse(ReadyGate.shooterInBand(Double.NaN, 2600));
        // a steady wheel whose reading jumps one count either way stays ready
        ReadyGate g = new ReadyGate();
        g.tolFrac = org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.SHOOTER_READY_TOL;
        g.tolAbs = org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.SHOOTER_READY_TOL_ABS_RPM;
        g.holdS = 0.06;
        boolean ready = false;
        for (int i = 0; i < 20; i++) {
            ready = g.update(i * 0.02, 2600 + (i % 2 == 0 ? 42.8 : -42.8), 2600);
        }
        assertTrue(ready);
    }

    @Test
    public void aRetargetIsNeverABall() {
        DipDetector d = new DipDetector();
        double t = 0;
        for (int i = 0; i < 10; i++, t += 0.02) {
            assertFalse(d.update(t, 2700, true, 2700));
        }
        // driver moved: target 2700 -> 2600 right after a kick; the wheel comes down 4 % in 50 ms
        double[] fall = {2680, 2640, 2600, 2595, 2600};
        for (double r : fall) {
            assertFalse("speed coming down to a new target is not a dip", d.update(t, r, true, 2600));
            t += 0.02;
        }
        for (int i = 0; i < 6; i++, t += 0.02) {
            d.update(t, 2600, true, 2600);                   // settled on the new target
        }
        assertTrue("a real ball afterwards still counts", d.update(t, 2500, true, 2600));
    }

    @Test
    public void anUnsettledReferenceIsNoDip() {
        DipDetector d = new DipDetector();
        double t = 0;
        double[] spinUp = {2300, 2450, 2560, 2620, 2560};       // overshoot and settle: 2620 -> 2560 is not a ball
        for (double r : spinUp) {
            assertFalse(d.update(t, r, true, 2600));
            t += 0.02;
        }
    }

    @Test
    public void aNewKickReArmsInsideTheWideReadyBand() {
        DipDetector d = new DipDetector();
        double t = 0;
        for (int i = 0; i < 8; i++, t += 0.02) {
            d.update(t, 2600, true, 2600);
        }
        assertTrue(d.update(t, 2500, true, 2600));            // ball 1
        t += 0.02;
        for (int i = 0; i < 8; i++, t += 0.02) {
            d.update(t, 2530, false, 2600);                  // back in the band (97 %) but below the 98 % re-arm
        }
        for (int i = 0; i < 6; i++, t += 0.02) {
            d.update(t, 2530, true, 2600);                   // feed resumed = ball 2 on its way
        }
        assertTrue("ball 2 counted", d.update(t, 2440, true, 2600));
    }

    @Test
    public void oneCountOfJitterIsNeverABall() {
        DipDetector d = new DipDetector();
        double t = 0;
        for (int i = 0; i < 100; i++, t += 0.02) {
            assertFalse(d.update(t, 2600 + (i % 3 == 0 ? 42.9 : i % 3 == 1 ? -42.9 : 0), true, 2600));
        }
    }}
