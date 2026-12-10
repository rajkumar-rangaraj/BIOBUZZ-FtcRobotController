package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ShotWindowTest {

    @Test
    public void lockedHoldsAndKicks() {
        ShotWindow w = new ShotWindow();
        assertEquals(ShotWindow.State.LOCKED, w.state());
        assertFalse(w.gateOpen());
        assertTrue(w.holding());
        assertTrue(w.kickerOn());
        assertFalse(w.feeding());
    }

    @Test
    public void fullVolley() {
        ShotWindow w = new ShotWindow();
        w.openS = 1.0;
        assertTrue(w.fire(0));
        w.update(0.1, false, true, true);
        assertEquals(ShotWindow.State.WAIT_SPEED, w.state());
        assertFalse(w.gateOpen());
        w.update(0.2, true, true, true);                    // at speed: back off first, gate still locked
        assertEquals(ShotWindow.State.BACKOFF, w.state());
        assertTrue(w.backingOff());
        assertFalse(w.gateOpen());
        assertFalse(w.holding());
        w.update(0.33, true, false, true);                  // backoffS 0.12: unlock, gate moving
        assertEquals(ShotWindow.State.OPEN, w.state());
        assertTrue(w.gateOpen());
        assertFalse("no feed before the gate arrived", w.feeding());
        assertFalse(w.backingOff());
        w.update(0.5, true, true, true);                    // arrived: feed
        assertTrue(w.feeding());
        w.update(1.4, true, true, false);
        assertEquals(ShotWindow.State.OPEN, w.state());
        w.update(1.5, true, true, false);                   // openS after arrival
        assertEquals(ShotWindow.State.STOPPING, w.state());
        assertTrue(w.gateOpen());
        assertFalse(w.feeding());
        assertTrue(w.kickerOn());
        w.update(1.6, true, true, true);                    // still from 1.6
        w.update(1.9, true, true, true);
        assertEquals(ShotWindow.State.STOPPING, w.state());
        w.update(1.96, true, true, true);
        assertEquals(ShotWindow.State.COAST, w.state());
        assertFalse("kicker off", w.kickerOn());
        assertTrue("gate still open while the kicker coasts", w.gateOpen());
        w.update(2.2, true, true, true);
        assertEquals(ShotWindow.State.COAST, w.state());
        w.update(2.32, true, false, true);
        assertEquals(ShotWindow.State.CLOSING, w.state());
        assertFalse(w.gateOpen());
        assertFalse(w.kickerOn());
        assertFalse(w.holding());
        w.update(2.7, true, false, true);                   // not arrived yet
        assertEquals(ShotWindow.State.CLOSING, w.state());
        w.update(2.71, true, true, true);
        assertEquals(ShotWindow.State.LOCKED, w.state());
        assertEquals(1, w.volleys());
    }

    @Test
    public void coastGoesBackWhenTheFeedMoves() {
        ShotWindow w = new ShotWindow();
        w.fire(0);
        w.update(0, true, true, true);
        w.update(0.2, true, true, true);
        w.abort(0.3, "test");
        w.update(0.4, true, true, true);
        w.update(0.8, true, true, true);
        assertEquals(ShotWindow.State.COAST, w.state());
        w.update(0.9, true, true, false);
        assertEquals(ShotWindow.State.STOPPING, w.state());
        assertTrue(w.gateOpen());
    }

    @Test
    public void startLocksBeforeAnythingPushes() {
        ShotWindow w = new ShotWindow();
        w.startClosed(0);
        assertFalse(w.gateOpen());
        assertFalse(w.kickerOn());
        assertFalse(w.holding());
        assertFalse(w.fire(0.1));
        w.update(0.29, true, true, true);
        assertEquals(ShotWindow.State.CLOSING, w.state());
        w.update(0.31, true, true, true);
        assertEquals(ShotWindow.State.LOCKED, w.state());
        assertEquals("START is not a volley", 0, w.volleys());
        assertTrue(w.holding());
        assertTrue(w.kickerOn());
    }

    @Test
    public void neverClosesOnAMovingFeed() {
        ShotWindow w = new ShotWindow();
        w.fire(0);
        w.update(0, true, true, false);
        w.update(0.2, true, true, false);
        w.abort(0.3, "test");
        assertEquals(ShotWindow.State.STOPPING, w.state());
        for (double t = 0.1; t < 10; t += 0.02) {
            w.update(t, true, true, t > 3 && t < 3.2);      // a short still run (0.2 s) is not enough
        }
        assertEquals(ShotWindow.State.STOPPING, w.state());
        assertTrue(w.gateOpen());
        assertTrue(w.message().contains("HELD OPEN"));
    }

    @Test
    public void fireGivesUpWithoutSpeed() {
        ShotWindow w = new ShotWindow();
        w.fire(0);
        w.update(3.9, false, true, true);
        assertEquals(ShotWindow.State.WAIT_SPEED, w.state());
        w.update(4.1, false, true, true);
        assertEquals(ShotWindow.State.LOCKED, w.state());
        assertFalse(w.gateOpen());
    }

    @Test
    public void fireIgnoredMidVolleyAndAbortBeforeOpen() {
        ShotWindow w = new ShotWindow();
        w.fire(0);
        assertFalse(w.fire(0.1));
        w.abort(0.2, "test");
        assertEquals(ShotWindow.State.LOCKED, w.state());
        assertEquals(0, w.volleys());
    }
}
