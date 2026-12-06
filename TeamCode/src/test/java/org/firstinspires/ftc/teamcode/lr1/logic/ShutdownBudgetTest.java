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
}
