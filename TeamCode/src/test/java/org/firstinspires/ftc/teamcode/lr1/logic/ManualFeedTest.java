package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ManualFeedTest {
    private static final double E = 1e-9;

    @Test
    public void holdBacksOffOpensThenFeedsOnlyWithTheFlywheelAtSpeed() {
        ManualFeed f = new ManualFeed();
        f.update(0.0, true, true);
        assertEquals(ManualFeed.State.BACKOFF, f.state());
        assertTrue(f.indexer < 0);
        assertFalse("never retract while backing off", f.blockerRetract);
        f.update(0.2, true, true);
        assertEquals(ManualFeed.State.OPEN, f.state());
        assertTrue(f.blockerRetract);
        assertEquals(0.0, f.kicker, E);
        f.update(0.7, true, false);
        assertEquals(ManualFeed.State.FEED, f.state());
        assertEquals("flywheel not ready: feed paused", 0.0, f.indexer + f.kicker, E);
        f.update(0.75, true, true);
        assertTrue(f.indexer > 0 && f.kicker > 0);
    }

    @Test
    public void releaseStopsTheFeedAtOnceAndClosesTheBlockerLater() {
        ManualFeed f = new ManualFeed();
        f.update(0.0, true, true);
        f.update(0.2, true, true);
        f.update(0.7, true, true);
        f.update(1.0, false, true);
        assertEquals(ManualFeed.State.CLOSING, f.state());
        assertEquals(0.0, f.indexer + f.kicker, E);
        assertTrue("blocker stays open until the feed is still", f.blockerRetract);
        f.update(1.35, false, true);
        assertEquals(ManualFeed.State.IDLE, f.state());
        assertFalse(f.blockerRetract);
    }

    @Test
    public void closingWaitsUntilTheFeedIsStillAndNeverClosesOnAMovingFeed() {
        ManualFeed f = new ManualFeed();
        f.update(0.0, true, true);
        f.update(0.2, true, true);
        f.update(0.7, true, true);
        f.update(1.0, false, true, true);
        f.update(1.25, false, true, true);                   // a ball still leaving: the still clock restarts
        f.update(1.4, false, true, false);
        assertEquals(ManualFeed.State.CLOSING, f.state());
        f.update(1.56, false, true, false);
        assertEquals(ManualFeed.State.IDLE, f.state());
        f.update(2.0, true, true);
        f.update(2.2, true, true);
        f.update(2.7, true, true);
        for (double t = 3.0; t < 4.5; t += 0.05) {
            f.update(t, false, true, true);                  // review 10 Dec: still moving = the gate stays OPEN
            assertEquals(ManualFeed.State.CLOSING, f.state());
            assertTrue(f.blockerRetract);
            assertEquals(0.0, f.indexer + f.kicker, E);
        }
        f.update(4.5, false, true, true);                    // the last movement
        assertTrue("reported", f.heldOpen());
        f.update(4.6, false, true, false);                   // still from 4.5: the close is retried ...
        f.update(4.79, false, true, false);
        assertEquals(ManualFeed.State.CLOSING, f.state());
        f.update(4.8, false, true, false);                   // ... and happens after CLOSE_S of stillness
        assertEquals(ManualFeed.State.IDLE, f.state());
        assertFalse(f.blockerRetract);
        assertFalse(f.heldOpen());
    }

    @Test
    public void closingEndsAfterExactlyCloseSStillOrCloseMaxSAtTheLatest() {
        ManualFeed f = new ManualFeed();
        f.update(0.0, true, true);
        f.update(0.2, true, true);
        f.update(0.7, true, true);
        f.update(1.0, false, true, false);                   // CLOSING from 1.0, still
        f.update(1.29, false, true, false);
        assertEquals(ManualFeed.State.CLOSING, f.state());
        f.update(1.3, false, true, false);
        assertEquals("still 0.3 s", ManualFeed.State.IDLE, f.state());
        f.update(2.0, true, true);
        f.update(2.2, true, true);
        f.update(2.7, true, true);
        f.update(3.0, false, true, true);                    // CLOSING from 3.0, always moving
        for (double t = 3.02; t < 3.99; t += 0.02) {
            f.update(t, false, true, true);
            assertEquals(ManualFeed.State.CLOSING, f.state());
        }
        assertFalse(f.heldOpen());
        f.update(4.0, false, true, true);
        assertEquals("never closed on a moving feed", ManualFeed.State.CLOSING, f.state());
        assertTrue("held open from closeMaxS after the close started", f.heldOpen());
        assertTrue(f.blockerRetract);
    }

    @Test
    public void theCloseTimersCountFromTheRealZeroPowerWrite() {
        ManualFeed f = new ManualFeed();
        f.update(0.0, true, true);
        f.update(0.2, true, true);
        f.update(0.7, true, true);
        f.update(1.0, false, true, false);                   // CLOSING decided at 1.0 ...
        f.feedWritten(1.2);                                  // ... the zero power really went out at 1.2
        f.update(1.49, false, true, false);
        assertEquals("still only 0.29 s since the write", ManualFeed.State.CLOSING, f.state());
        f.update(1.5, false, true, false);
        assertEquals(ManualFeed.State.IDLE, f.state());
        f.update(2.0, true, true);
        f.update(2.2, true, true);
        f.update(2.7, true, true);
        f.update(3.0, false, true, true);
        f.feedWritten(3.1);
        for (double t = 3.02; t < 4.09; t += 0.02) {
            f.update(t, false, true, true);
            assertEquals(ManualFeed.State.CLOSING, f.state());
        }
        assertFalse(f.heldOpen());
        f.update(4.1, false, true, true);
        assertTrue("closeMaxS after the real write", f.heldOpen());
        assertEquals(ManualFeed.State.CLOSING, f.state());
    }

    @Test
    public void aGateHeldOpenReopensOnANewShootRequest() {
        ManualFeed f = new ManualFeed();
        f.update(0.0, true, true);
        f.update(0.2, true, true);
        f.update(0.7, true, true);
        for (double t = 1.0; t < 2.2; t += 0.05) {
            f.update(t, false, true, true);
        }
        assertTrue(f.heldOpen());
        f.update(2.25, true, true, true);                    // RB again: back to OPEN, the fault clears
        assertEquals(ManualFeed.State.OPEN, f.state());
        assertFalse(f.heldOpen());
        assertTrue(f.blockerRetract);
    }

    @Test
    public void abortClosesEverythingAtOnce() {
        ManualFeed f = new ManualFeed();
        f.update(0.0, true, true);
        f.update(0.2, true, true);
        f.update(0.7, true, true);
        f.abort(0.8);
        assertEquals(ManualFeed.State.IDLE, f.state());
        assertFalse(f.blockerRetract);
        assertEquals(0.0, f.indexer + f.kicker, E);
    }
}
