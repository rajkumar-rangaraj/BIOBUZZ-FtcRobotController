package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

/** review round 2 #1: the STOP interrupt must not cut the end-of-OpMode waits short */
public class StillWaitTest {
    @Test
    public void anInterruptedThreadStillWaitsForTheFeedToStop() {
        long[] now = {0};
        Thread.currentThread().interrupt();                 // STOP was pressed
        StillWait.Result r = StillWait.waitStill(() -> now[0], nanos -> {
            now[0] += nanos;
            return false;
        }, () -> { }, () -> now[0] < 200_000_000L ? 500 : 0, 20, 0.30, 0.35);
        assertFalse("the flag is cleared during the wait", Thread.interrupted());
        assertTrue("the interrupt is reported back", r.interrupted);
        assertFalse("moving until 0.2 s, deadline 0.35 s: not still", r.still);
        assertTrue("waited to the deadline, not cut short: " + now[0], now[0] >= 350_000_000L);
        assertTrue(now[0] < 361_000_000L);
    }

    @Test
    public void stillFeedEndsTheWaitEarly() {
        long[] now = {0};
        StillWait.Result r = StillWait.waitStill(() -> now[0], nanos -> {
            now[0] += nanos;
            return false;
        }, () -> { }, () -> now[0] < 30_000_000L ? 500 : 0, 20, 0.30, 0.35);
        assertTrue(r.still);
        assertTrue("ended at " + now[0], now[0] >= 300_000_000L && now[0] < 350_000_000L);
    }

    @Test
    public void parkDoesNotThrowAndReallyPausesWhenInterrupted() {
        Thread.currentThread().interrupt();
        long t0 = System.nanoTime();
        boolean seen = StillWait.PARK.pause(20_000_000L);   // Thread.sleep would throw at once here
        long took = System.nanoTime() - t0;
        assertTrue(seen);
        assertFalse(Thread.interrupted());
        assertTrue("paused " + took / 1e6 + " ms", took >= 15_000_000L);
    }

    /** review round 4 #3: BLOCK only after confirmed stillness AND with writes allowed; a deadline leaves it open */
    @Test
    public void blockOnlyWhenStillWasConfirmedAndWritesAreAllowed() {
        for (int k = 0; k < 3; k++) {
            long[] now = {0};
            boolean neverStill = k == 0, writesBlocked = k == 1;
            boolean[] blocked = {false};
            StillWait.Result r = StillWait.blockWhenStill(() -> now[0], nanos -> {
                now[0] += nanos;
                return false;
            }, () -> { }, () -> neverStill ? 500 : 0, 20, 0.30, 0.35, () -> writesBlocked, () -> blocked[0] = true);
            if (k == 0) {
                assertFalse(r.still);
                assertFalse("deadline first: the blocker stays retracted", blocked[0]);
            } else if (k == 1) {
                assertTrue(r.still);
                assertFalse("writes refused (after a STOP): nothing sent", blocked[0]);
            } else {
                assertTrue(blocked[0]);
            }
        }
    }

    /** review round 5 #1: a first reading after the deadline never counts (no "still" without a real still window) */
    @Test
    public void aFirstReadingAfterTheDeadlineIsNotStill() {
        long[] now = {0};
        boolean[] first = {true}, blocked = {false};
        StillWait.Result r = StillWait.blockWhenStill(() -> now[0], nanos -> {
            now[0] += nanos;
            return false;
        }, () -> {
            if (first[0]) {
                first[0] = false;
                now[0] += 360_000_000L;                     // the first hub read takes 360 ms
            }
        }, () -> 0, 20, 0.30, 0.35, () -> false, () -> blocked[0] = true);
        assertFalse(r.still);
        assertFalse(blocked[0]);
    }

    /** 11 Dec: a parked indexer reads -20 / 0 / +20 (one count): still at INDEXER_STILL_TPS (the old 20 never was) */
    @Test
    public void aParkedEncoderReadingPlusMinus20IsStill() {
        long[] now = {0};
        double[] noise = {-20, 0, 20};
        int[] n = {0};
        boolean[] blocked = {false};
        StillWait.Result r = StillWait.blockWhenStill(() -> now[0], nanos -> {
            now[0] += nanos;
            return false;
        }, () -> { }, () -> noise[n[0]++ % 3], LR1Config.INDEXER_STILL_TPS, 0.30, 0.35, () -> false,
                () -> blocked[0] = true);
        assertTrue(r.still);
        assertTrue("LOCKED", blocked[0]);
        n[0] = 0;
        StillWait.Result old = StillWait.waitStill(() -> now[0], nanos -> {
            now[0] += nanos;
            return false;
        }, () -> { }, () -> noise[n[0]++ % 3], 20, 0.30, 0.35);
        assertFalse("the old 20 t/s threshold never read still", old.still);
    }

    /** review round 5 #1: the still window starts at the first still reading; an invalid reading restarts it */
    @Test
    public void theStillWindowStartsAtTheFirstValidStillReading() {
        long[] now = {0};
        int[] reads = {0};
        StillWait.Result r = StillWait.waitStill(() -> now[0], nanos -> {
            now[0] += nanos;
            return false;
        }, () -> {
            if (reads[0]++ == 0) {
                now[0] += 100_000_000L;                     // a slow first read: the window must not include it
            }
        }, () -> now[0] < 150_000_000L ? Double.NaN : 0, 20, 0.30, 0.60);
        assertTrue(r.still);
        assertTrue("ended at " + now[0], now[0] >= 450_000_000L);
    }
}
