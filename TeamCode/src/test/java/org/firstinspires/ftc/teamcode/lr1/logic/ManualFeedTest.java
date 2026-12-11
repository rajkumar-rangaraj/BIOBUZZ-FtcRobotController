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
        for (int i = 0; i < 50; i++) {                       // 3.0 .. 3.98: moving = the gate stays OPEN ...
            f.update(3.0 + i * DT, false, true, true);
            assertEquals(ManualFeed.State.CLOSING, f.state());
            assertTrue(f.blockerRetract);
            assertEquals(0.0, f.indexer + f.kicker, E);
        }
        assertFalse(f.closeCapped());
        f.update(4.0, false, true, true);                    // ... 11 Dec: but never longer than the 1 s cap
        assertEquals(ManualFeed.State.IDLE, f.state());
        assertFalse(f.blockerRetract);
        assertTrue("reported", f.closeCapped());
    }

    @Test
    public void closingEndsAfterExactlyCloseSStillAndLocksAtTheCapPastCloseMaxS() {
        ManualFeed f = feeding();
        run(f, 1.0, 15, false);                              // CLOSING from 1.0, still .. 1.28
        assertEquals(ManualFeed.State.CLOSING, f.state());
        f.update(1.30, false, true, false);
        assertEquals("still 0.3 s", ManualFeed.State.IDLE, f.state());
        assertFalse(f.closeCapped());
        f.update(2.0, true, true);
        f.update(2.2, true, true);
        f.update(2.7, true, true);
        for (int i = 0; i < 50; i++) {                       // CLOSING from 3.0, always moving .. 3.98
            f.update(3.0 + i * DT, false, true, true);
            assertEquals(ManualFeed.State.CLOSING, f.state());
        }
        f.update(4.0, false, true, true);
        assertEquals("11 Dec: LOCKED by the cap", ManualFeed.State.IDLE, f.state());
        assertTrue(f.closeCapped());
        assertFalse(f.blockerRetract);
        f.update(4.5, true, true);
        assertFalse("a new SHOOT clears the report", f.closeCapped());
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
        assertFalse(f.closeCapped());
        f.update(4.1, false, true, true);
        assertTrue("the cap counts from the real write", f.closeCapped());
        assertEquals(ManualFeed.State.IDLE, f.state());
    }

    @Test
    public void reviewTheStillClockStartsAtTheFirstStillSampleAndRestartsAfterAStaleGap() {
        ManualFeed f = feeding();
        f.closeMaxS = 10;                                    // the still clock alone (the 1 s cap is tested above)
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
        run(f, 1.0, 26, true);                               // moving .. 1.50
        f.restartStill(1.52);                                // power taken off again in the 1.52 loop ...
        f.update(1.52, false, true, false);
        f.feedWritten(1.595);                                // ... and the zero write really went out 75 ms later
        run(f, 1.54, 17, false);                             // still samples .. 1.86 (< 0.3 s after 1.595)
        assertEquals(ManualFeed.State.CLOSING, f.state());
        f.update(1.90, false, true, false);                  // 0.305 s after the write
        assertEquals(ManualFeed.State.IDLE, f.state());
        assertFalse("closed by the still rule, not the cap", f.closeCapped());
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
        assertFalse(f.closeCapped());
        now[0] = 1.33;                                       // the next sample is fresh: it decides
        f.update(1.32, false, true, false, 1.32);
        assertEquals(ManualFeed.State.IDLE, f.state());
    }

    @Test
    public void aClosingGateReopensOnANewShootRequest() {
        ManualFeed f = feeding();
        run(f, 1.0, 30, true);                               // closing, moving .. 1.58
        f.update(1.60, true, true, true);                    // RB again: back to OPEN
        assertEquals(ManualFeed.State.OPEN, f.state());
        assertFalse(f.closeCapped());
        assertTrue(f.blockerRetract);
    }

    /**
     * hold-to-shoot (as ShootRig) + review round 1: held = UNLOCK at once, feed 0.9 + kicker only OPEN_DELAY_S later;
     * released = feed 0 at once, LOCK on the next still sample, or after HOLD_CLOSE_MAX_S on a moving stack
     */
    @Test
    public void holdToShootOpensWaitsTheOpenDelayFeedsAndLocksOnceStill() {
        ManualFeed f = new ManualFeed();
        f.holdToShoot = true;
        f.update(0.0, false, true);
        assertEquals(ManualFeed.State.IDLE, f.state());
        assertFalse(f.blockerRetract);
        f.update(0.02, true, true, true);
        assertEquals("no back-off", ManualFeed.State.OPEN, f.state());
        assertTrue("UNLOCK at once", f.blockerRetract);
        assertEquals("no feed onto the still-closing lock", 0.0, f.indexer + f.kicker, E);
        f.update(0.12, true, true, true);
        assertEquals("still inside the open delay", 0.0, f.indexer + f.kicker, E);
        f.update(0.14, true, true, true);                    // 0.12 s after the unlock
        assertEquals(ManualFeed.State.FEED, f.state());
        assertEquals(0.9, f.indexer, E);
        assertEquals(1.0, f.kicker, E);
        f.update(0.16, true, false, true);
        assertEquals("flywheel not ok: paused, gate stays open", 0.0, f.indexer + f.kicker, E);
        assertTrue(f.blockerRetract);
        // released, the stack still moving: feed 0 at once, the gate stays open
        f.update(0.20, false, true, true);
        assertEquals(ManualFeed.State.CLOSING, f.state());
        assertTrue(f.blockerRetract);
        assertEquals(0.0, f.indexer + f.kicker, E);
        f.update(0.22, false, true, false);                  // the next sample reads still, but the kicker went to
        assertTrue("0 at 0.16: still coasting (review rounds 2 / 3)", f.blockerRetract);
        f.update(0.24, false, true, false);
        assertTrue(f.blockerRetract);
        f.update(0.26, false, true, false);                  // 0.10 s after the kicker's first zero: LOCK
        assertEquals(ManualFeed.State.IDLE, f.state());
        assertFalse(f.blockerRetract);
        // again; this time it keeps reading moving: LOCK at HOLD_CLOSE_MAX_S, never later
        f.update(1.0, true, true, true);
        f.update(1.12, true, true, true);
        assertEquals(ManualFeed.State.FEED, f.state());
        f.update(1.20, false, true, true);
        for (int i = 1; i < 7; i++) {                        // 1.22 .. 1.32
            f.update(1.20 + i * DT, false, true, true);
            assertTrue("open while moving, " + i, f.blockerRetract);
        }
        f.update(1.35, false, true, true);
        assertFalse("LOCKED at the 0.15 s cap", f.blockerRetract);
        assertFalse("the normal path, no 1 s cap report", f.closeCapped());
        // released and re-pressed while still closing: the gate never left open - feed again at once
        f.update(2.0, true, true, true);
        f.update(2.12, true, true, true);
        f.update(2.20, false, true, true);
        f.update(2.22, true, true, true);
        assertEquals(ManualFeed.State.FEED, f.state());
    }

    /** review round 1: in the release loop the reading belongs to the feeding - only a NEW sample may prove still */
    @Test
    public void holdToShootNeverLocksInTheReleaseLoop() {
        ManualFeed f = new ManualFeed();
        f.holdToShoot = true;
        f.update(0.0, true, true, false);
        f.update(0.12, true, true, false);
        f.update(0.20, false, true, false, 0.20);            // released; this sample says "still" but is old news
        assertTrue(f.blockerRetract);
        f.update(0.22, false, true, false, 0.20);            // the same sample again (no new read)
        assertTrue(f.blockerRetract);
        f.update(0.24, false, true, false, 0.24);            // a new still sample, the kicker off only 0.04 s
        assertTrue(f.blockerRetract);
        f.update(0.30, false, true, false, 0.30);            // the kicker's coast over too
        assertFalse(f.blockerRetract);
    }

    /** review round 2: tap, release, re-press inside OPEN_DELAY_S - FEED only once the FIRST unlock is 0.12 s old */
    @Test
    public void aRePressInsideTheOpenDelayKeepsTheFirstUnlocksTimer() {
        ManualFeed f = new ManualFeed();
        f.holdToShoot = true;
        f.update(1.00, true, true, false);                   // UNLOCK
        f.update(1.02, false, true, false);                  // release
        assertEquals(ManualFeed.State.CLOSING, f.state());
        f.update(1.04, true, true, false);                   // re-press 0.04 s after the unlock
        assertEquals("back to OPEN, no feed", ManualFeed.State.OPEN, f.state());
        assertEquals(0.0, f.indexer + f.kicker, E);
        f.update(1.10, true, true, false);
        assertEquals(ManualFeed.State.OPEN, f.state());
        f.update(1.12, true, true, false);                   // 0.12 s after the FIRST unlock (not the re-press)
        assertEquals(ManualFeed.State.FEED, f.state());
        assertTrue(f.indexer > 0);
        // past the delay a re-press while closing feeds at once
        f.update(1.20, false, true, true);
        f.update(1.22, true, true, true);
        assertEquals(ManualFeed.State.FEED, f.state());
    }

    /** review round 2: the open delay counts from the REAL unlock write (a slow loop cannot shorten it) */
    @Test
    public void theOpenDelayCountsFromTheRealUnlockWrite() {
        ManualFeed f = new ManualFeed();
        f.holdToShoot = true;
        f.update(1.00, true, true, false);                   // loop starts at 1.00 ...
        f.unlockWritten(1.08);                               // ... the unlock really went out at 1.08
        f.update(1.12, true, true, false);
        assertEquals("only 0.04 s after the real write", ManualFeed.State.OPEN, f.state());
        f.update(1.18, true, true, false);
        assertEquals(ManualFeed.State.OPEN, f.state());
        f.update(1.20, true, true, false);
        assertEquals(ManualFeed.State.FEED, f.state());
        f.unlockWritten(1.25);                               // a later write report changes nothing
        f.update(1.22, true, true, false);
        assertEquals(ManualFeed.State.FEED, f.state());
    }

    /** review round 2: released with the stack already still - the LOCK waits KICKER_COAST_S after the kicker's write */
    @Test
    public void theLockWaitsForTheKickersCoastEvenOnAStillStack() {
        ManualFeed f = new ManualFeed();
        f.holdToShoot = true;
        f.update(1.00, true, true, false);
        f.update(1.12, true, true, false);
        assertTrue(f.kicker > 0);
        f.feedWritten(1.13);                                 // the kicker's last powered write
        f.update(1.14, false, true, false);                  // released, still
        f.feedWritten(1.15);                                 // review round 3: the coast starts at this ZERO write
        f.update(1.16, false, true, false);                  // a new still sample, kicker 0.01 s off
        assertTrue("the kicker still coasts", f.blockerRetract);
        f.update(1.24, false, true, false);                  // 0.09 s
        assertTrue(f.blockerRetract);
        f.update(1.25, false, true, false);                  // 0.10 s after the kicker's first zero write
        assertFalse(f.blockerRetract);
    }

    /** review round 3: a SLOW release loop - the coast counts from the real zero write, not the last powered one */
    @Test
    public void aDelayedReleaseWriteStillGivesTheKickerItsFullCoast() {
        ManualFeed f = new ManualFeed();
        f.holdToShoot = true;
        f.update(1.00, true, true, false);
        f.update(1.12, true, true, false);
        f.feedWritten(1.13);                                 // the kicker's last powered write
        f.update(1.14, false, true, false);                  // release decided at 1.14 ...
        f.feedWritten(1.30);                                 // ... the zero power really went out at 1.30 (slow loop)
        for (double t = 1.32; t < 1.395; t += DT) {          // still samples 1.32 .. 1.38
            f.update(t, false, true, false);
            assertTrue("coast only " + (t - 1.30) + " s after the real zero write", f.blockerRetract);
        }
        f.update(1.40, false, true, false);                  // 0.10 s after the real zero write
        assertFalse(f.blockerRetract);
        // a moving stack: the 0.15 s cap counts from the same real write
        f.update(2.00, true, true, true);
        f.update(2.12, true, true, true);
        f.update(2.14, false, true, true);
        f.feedWritten(2.30);
        f.update(2.44, false, true, true);
        assertTrue(f.blockerRetract);
        f.update(2.45, false, true, true);
        assertFalse("LOCKED at the cap, 0.15 s after the real zero write", f.blockerRetract);
    }

    /** review round 3: an LB pause (flywheel-ok false) is the kicker's first zero too - its coast counts from there */
    @Test
    public void aPauseBeforeTheReleaseStartsTheCoastAtThePause() {
        ManualFeed f = new ManualFeed();
        f.holdToShoot = true;
        f.update(1.00, true, true, false);
        f.update(1.12, true, true, false);                   // kicker on
        f.update(1.14, true, false, false);                  // paused (LB / sag): kicker 0
        f.feedWritten(1.15);
        f.update(1.30, false, true, false);                  // released long after the pause
        f.update(1.32, false, true, false);                  // new still sample, the kicker stopped 0.17 s ago
        assertFalse(f.blockerRetract);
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