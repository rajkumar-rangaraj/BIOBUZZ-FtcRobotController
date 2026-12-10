package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ManualFeedTest {
    private static final double E = 1e-9, DT = 0.02;

    /** n loops of DT from {@code from} (exact times, no float drift); returns the last time */
    private static double run(ManualFeed f, double from, int n, boolean moving) {
        for (int i = 0; i < n; i++) {
            f.update(from + i * DT, false, true, moving);
        }
        return from + (n - 1) * DT;
    }

    /** back-off, open, feed: CLOSING starts with the next release */
    private static ManualFeed feeding() {
        ManualFeed f = new ManualFeed();
        f.update(0.0, true, true);
        f.update(0.2, true, true);
        f.update(0.7, true, true);
        assertEquals(ManualFeed.State.FEED, f.state());
        return f;
    }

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
        ManualFeed f = feeding();
        f.update(1.0, false, true);
        assertEquals(ManualFeed.State.CLOSING, f.state());
        assertEquals(0.0, f.indexer + f.kicker, E);
        assertTrue("blocker stays open until the feed is still", f.blockerRetract);
        run(f, 1.02, 14, false);                             // up to 1.28
        assertEquals(ManualFeed.State.CLOSING, f.state());
        f.update(1.30, false, true);
        assertEquals(ManualFeed.State.IDLE, f.state());
        assertFalse(f.blockerRetract);
    }

    @Test
    public void closingWaitsUntilTheFeedIsStillAndNeverClosesOnAMovingFeed() {
        ManualFeed f = feeding();
        run(f, 1.0, 13, true);                               // a ball still leaving until 1.24
        run(f, 1.26, 15, false);                             // still from 1.26 .. 1.54
        assertEquals(ManualFeed.State.CLOSING, f.state());
        f.update(1.56, false, true, false);
        assertEquals(ManualFeed.State.IDLE, f.state());
        f.update(2.0, true, true);
        f.update(2.2, true, true);
        f.update(2.7, true, true);
        for (int i = 0; i <= 75; i++) {                      // 3.0 .. 4.5: review 10 Dec - moving = the gate stays OPEN
            f.update(3.0 + i * DT, false, true, true);
            assertEquals(ManualFeed.State.CLOSING, f.state());
            assertTrue(f.blockerRetract);
            assertEquals(0.0, f.indexer + f.kicker, E);
        }
        assertTrue("reported", f.heldOpen());
        run(f, 4.52, 15, false);                             // still from 4.52: the close is retried ...
        assertEquals(ManualFeed.State.CLOSING, f.state());
        f.update(4.82, false, true, false);                  // ... and happens after CLOSE_S of stillness
        assertEquals(ManualFeed.State.IDLE, f.state());
        assertFalse(f.blockerRetract);
        assertFalse(f.heldOpen());
    }

    @Test
    public void closingEndsAfterExactlyCloseSStillAndIsHeldOpenPastCloseMaxS() {
        ManualFeed f = feeding();
        run(f, 1.0, 15, false);                              // CLOSING from 1.0, still .. 1.28
        assertEquals(ManualFeed.State.CLOSING, f.state());
        f.update(1.30, false, true, false);
        assertEquals("still 0.3 s", ManualFeed.State.IDLE, f.state());
        f.update(2.0, true, true);
        f.update(2.2, true, true);
        f.update(2.7, true, true);
        for (int i = 0; i < 50; i++) {                       // CLOSING from 3.0, always moving .. 3.98
            f.update(3.0 + i * DT, false, true, true);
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
        ManualFeed f = feeding();
        f.update(1.0, false, true, false);                   // CLOSING decided at 1.0 ...
        f.feedWritten(1.2);                                  // ... the zero power really went out at 1.2
        run(f, 1.02, 24, false);                             // .. 1.48
        assertEquals("still only 0.28 s since the write", ManualFeed.State.CLOSING, f.state());
        f.update(1.50, false, true, false);
        assertEquals(ManualFeed.State.IDLE, f.state());
        f.update(2.0, true, true);
        f.update(2.2, true, true);
        f.update(2.7, true, true);
        f.update(3.0, false, true, true);
        f.feedWritten(3.1);
        for (int i = 1; i < 55; i++) {                       // 3.02 .. 4.08
            f.update(3.0 + i * DT, false, true, true);
            assertEquals(ManualFeed.State.CLOSING, f.state());
        }
        assertFalse(f.heldOpen());
        f.update(4.1, false, true, true);
        assertTrue("closeMaxS after the real write", f.heldOpen());
        assertEquals(ManualFeed.State.CLOSING, f.state());
    }

    @Test
    public void reviewTheStillClockStartsAtTheFirstStillSampleAndRestartsAfterAStaleGap() {
        ManualFeed f = feeding();
        run(f, 1.0, 11, true);                               // moving .. 1.20
        f.update(1.51, false, true, false);                  // 310 ms later the FIRST still sample: no close yet
        assertEquals(ManualFeed.State.CLOSING, f.state());
        assertTrue(f.blockerRetract);
        run(f, 1.53, 14, false);                             // still .. 1.79 (0.28 s after 1.51)
        assertEquals(ManualFeed.State.CLOSING, f.state());
        f.update(1.95, false, true, false);                  // a 160 ms gap: stale, the still clock restarts here
        assertEquals(ManualFeed.State.CLOSING, f.state());
        run(f, 1.97, 14, false);                             // .. 2.23
        assertEquals(ManualFeed.State.CLOSING, f.state());
        f.update(2.25, false, true, false);                  // 0.30 s of fresh, dense still samples
        assertEquals(ManualFeed.State.IDLE, f.state());
    }

    @Test
    public void reviewTheStaleGapIsJudgedOnTheRealSampleTimes() {
        ManualFeed f = feeding();
        f.update(1.0, false, true, true, 1.0);               // CLOSING, moving
        for (int i = 1; i <= 10; i++) {                      // loop starts every 20 ms ...
            double t = 1.0 + i * DT;
            double sample = i <= 5 ? t : t + 0.15;           // ... but from loop 6 a slow read delays the sample 150 ms
            f.update(t, false, true, false, sample);
        }
        // still samples at 1.02 .. 1.10, then 1.27 .. 1.35: the 170 ms sample gap restarts the window at 1.27
        assertEquals(ManualFeed.State.CLOSING, f.state());
        for (int i = 11; i <= 19; i++) {                     // samples 1.37 .. 1.53 (0.26 s after 1.27)
            f.update(1.0 + i * DT, false, true, false, 1.15 + i * DT);
            assertEquals("loop-start times would hide the gap", ManualFeed.State.CLOSING, f.state());
        }
        f.update(1.0 + 21 * DT, false, true, false, 1.15 + 21 * DT);   // sample 1.57 = 0.30 s after 1.27
        assertEquals(ManualFeed.State.IDLE, f.state());
    }

    @Test
    public void reviewRestartStillCountsFromTheNextRealZeroWrite() {
        ManualFeed f = feeding();
        run(f, 1.0, 60, true);                               // held open, moving .. 2.18
        assertTrue(f.heldOpen());
        f.restartStill(2.20);                                // power taken off again in the 2.20 loop ...
        f.update(2.20, false, true, false);
        f.feedWritten(2.275);                                // ... and the zero write really went out 75 ms later
        run(f, 2.22, 17, false);                             // still samples .. 2.54 (< 0.3 s after 2.275)
        assertEquals(ManualFeed.State.CLOSING, f.state());
        f.update(2.58, false, true, false);                  // 0.305 s after the write
        assertEquals(ManualFeed.State.IDLE, f.state());
    }

    @Test
    public void reviewNoLockOnASampleThatIsStaleByTheFreshClock() {
        ManualFeed f = feeding();
        double[] now = {0};
        f.now = () -> now[0];
        for (int i = 0; i <= 14; i++) {                      // still samples 1.00 .. 1.28, fresh
            now[0] = 1.0 + i * DT;
            f.update(1.0 + i * DT, false, true, false, 1.0 + i * DT);
        }
        assertEquals(ManualFeed.State.CLOSING, f.state());
        now[0] = 1.30 + 0.12;                                // the 1.30 sample completes the window, but a slow read
        f.update(1.30, false, true, false, 1.30);            // after it makes it 120 ms old at the decision
        assertEquals("no LOCK on a 120 ms old sample", ManualFeed.State.CLOSING, f.state());
        assertFalse(f.heldOpen());
        now[0] = 1.33;                                       // the next sample is fresh: it decides
        f.update(1.32, false, true, false, 1.32);
        assertEquals(ManualFeed.State.IDLE, f.state());
    }

    @Test
    public void aGateHeldOpenReopensOnANewShootRequest() {
        ManualFeed f = feeding();
        run(f, 1.0, 60, true);                               // .. 2.18
        assertTrue(f.heldOpen());
        f.update(2.25, true, true, true);                    // RB again: back to OPEN, the fault clears
        assertEquals(ManualFeed.State.OPEN, f.state());
        assertFalse(f.heldOpen());
        assertTrue(f.blockerRetract);
    }

    @Test
    public void abortClosesEverythingAtOnce() {
        ManualFeed f = feeding();
        f.abort(0.8);
        assertEquals(ManualFeed.State.IDLE, f.state());
        assertFalse(f.blockerRetract);
        assertEquals(0.0, f.indexer + f.kicker, E);
    }
}