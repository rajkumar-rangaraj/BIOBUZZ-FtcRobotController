package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** review 1 Dec fixes: credible dips, NaN readiness, gentle G407 count lowering, D-pad with a pending check */
public class FeedGateFixesTest {
    @Test
    public void dipIsThreePercentBelowTheBestOfTheLastTenthOfASecond() {
        DipDetector d = new DipDetector();
        assertFalse(d.update(0.00, 2600, true));
        assertFalse(d.update(0.02, 2590, true));
        assertFalse("2.5 % below the best is no ball", d.update(0.04, 2535, true));
        assertTrue(d.update(0.06, 2500, true));            // 3.8 % below 2600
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
}
