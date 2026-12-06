package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** review round 3 #2: one shutdown deadline; optional steps shrink / are skipped; a hanging close never blocks */
public class ShutdownBudgetTest {
    @Test
    public void optionalStepsOnlyGetWhatIsLeftAfterTheReserve() {
        long[] now = {0};
        ShutdownBudget b = new ShutdownBudget(() -> now[0], 0.60, 0.20);
        assertEquals("blocker wait: full 0.35 s", 0.35, b.grant(0.35, 0.05), 1e-9);
        now[0] += 350_000_000L;                             // it used all of it
        assertEquals("turret settle shortened to what is left", 0.05, b.grant(0.30, 0.04), 1e-9);
        now[0] += 30_000_000L;
        assertEquals("too little left: skipped", 0, b.grant(0.30, 0.04), 1e-9);
        assertEquals(0.22, b.remainingS(), 1e-9);
        now[0] += 1_000_000_000L;
        assertEquals(0, b.remainingS(), 1e-9);
    }

    @Test
    public void aHangingCloseDoesNotHoldTheStopThread() {
        long t0 = System.nanoTime();
        boolean done = ShutdownBudget.runBounded(() -> {
            try {
                Thread.sleep(5000);                         // a VisionPortal close that hangs
            } catch (InterruptedException ignored) {
                // test
            }
        }, 0.10, "test-close");
        double took = (System.nanoTime() - t0) / 1e9;
        assertFalse(done);
        assertTrue("returned after " + took + " s", took < 0.5);
        assertTrue(ShutdownBudget.runBounded(() -> { }, 0.5, "test-fast"));
    }

    /** review round 4 #4: both closes run at once and are waited for only until the ONE original deadline */
    @Test
    public void closesRunInParallelAgainstTheOriginalDeadline() {
        long t0 = System.nanoTime();
        ShutdownBudget b = new ShutdownBudget(StillWait.SYSTEM, 0.30, 0.05);
        Runnable slow = () -> {
            long end = System.nanoTime() + 200_000_000L;
            while (System.nanoTime() < end) {
                Thread.yield();
            }
        };
        Thread a = ShutdownBudget.startDaemon(slow, "close-a");
        Thread c = ShutdownBudget.startDaemon(slow, "close-b");
        assertTrue("two 0.2 s closes finish within 0.3 s together", b.awaitAll(a, c, null));
        Thread hang = ShutdownBudget.startDaemon(() -> {
            try {
                Thread.sleep(5000);
            } catch (InterruptedException ignored) {
                // test
            }
        }, "close-hang");
        assertFalse(b.awaitAll(hang));
        double took = (System.nanoTime() - t0) / 1e9;
        assertTrue("never past the deadline: " + took, took < 0.40);
    }
}
