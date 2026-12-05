package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class HeadingHoldTest {
    private static final double DB = 0.05, E = 1e-9;

    @Test
    public void driftToTheRightIsTurnedBackLeft() {
        HeadingHold h = new HeadingHold();
        assertEquals(0.0, h.update(0.0, 0.0, 0.0, true, DB), E);         // locks heading 0
        assertTrue(h.holding());
        double rx = h.update(0.1, Math.toRadians(-5), 0.0, true, DB);    // drifted clockwise (right)
        assertTrue("turn back counter-clockwise = negative stick", rx < 0);
        assertEquals(-1.2 * Math.toRadians(5), rx, 1e-6);
    }

    @Test
    public void theDriverTurnsFreelyAndTheNewHeadingIsLockedAfterSettling() {
        HeadingHold h = new HeadingHold();
        h.update(0.0, 0.0, 0.0, true, DB);
        assertEquals(0.6, h.update(0.1, 0.3, 0.6, true, DB), E);         // driver turns: passed through
        assertFalse(h.holding());
        assertEquals(0.0, h.update(0.2, 0.5, 0.0, true, DB), E);         // released: still settling
        assertFalse(h.holding());
        h.update(0.4, 0.55, 0.0, true, DB);                              // settled: locks 0.55
        assertTrue(h.holding());
        assertTrue(h.update(0.5, 0.60, 0.0, true, DB) > 0);              // drifted CCW: turn back CW
    }

    @Test
    public void noHoldWhileStandingStillOrDisabled() {
        HeadingHold h = new HeadingHold();
        assertEquals(0.0, h.update(0.0, 0.3, 0.0, false, DB), E);
        assertFalse(h.holding());
        h.enabled = false;
        assertEquals(0.0, h.update(0.1, 0.3, 0.0, true, DB), E);
        assertFalse(h.holding());
    }

    @Test
    public void aRunawayErrorSwitchesTheHoldOffUntilReset() {
        HeadingHold h = new HeadingHold();
        h.update(0.0, 0.0, 0.0, true, DB);
        assertEquals(0.0, h.update(0.1, Math.toRadians(40), 0.0, true, DB), E);
        assertTrue(h.faulted());
        assertEquals(0.0, h.update(0.2, Math.toRadians(41), 0.0, true, DB), E);
        h.reset();
        h.update(0.3, Math.toRadians(41), 0.0, true, DB);
        assertTrue(h.holding());
    }

    @Test
    public void theCorrectionIsCappedAndWrapsAcross180() {
        HeadingHold h = new HeadingHold();
        h.update(0.0, Math.toRadians(179), 0.0, true, DB);
        double rx = h.update(0.1, Math.toRadians(-178), 0.0, true, DB);  // 3 deg CCW past 180
        assertTrue(rx > 0 && rx < 0.1);
        h.reset();
        h.faultRad = Math.toRadians(90);
        h.update(0.2, 0.0, 0.0, true, DB);
        assertEquals("turned CCW: capped clockwise correction", 0.35, h.update(0.3, Math.toRadians(60), 0.0, true, DB), E);
    }
}
