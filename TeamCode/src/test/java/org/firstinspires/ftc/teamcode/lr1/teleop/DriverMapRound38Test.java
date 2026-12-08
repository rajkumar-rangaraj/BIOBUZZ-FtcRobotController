package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * review round 38: the BACK_OFF reverse budget counts only intervals with reverse power really applied (not a guard
 * OFF / retry); FEED STUCK and the first-dip clock count real elapsed time of their eligible intervals
 */
public class DriverMapRound38Test {
    private static Object field(Object o, String name) {
        try {
            java.lang.reflect.Field f = o.getClass().getDeclaredField(name);
            f.setAccessible(true);
            return f.get(o);
        } catch (ReflectiveOperationException e) {
            throw new AssertionError(e);
        }
    }

    /** #1: a brief stall trips the indexer guard (OFF 0.5 s, retry), then the clearance comes: no BACK-OFF fault */
    @Test
    public void aGuardRetryDoesNotUseTheReverseBudget() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(2);
        double[] t0 = {Double.NaN};
        s.extra = i -> {
            if (s.logic.gate() != DriverMapLogic.Gate.BACK_OFF) {
                return;
            }
            if (Double.isNaN(t0[0])) {
                t0[0] = i.t;
            }
            double tb = i.t - t0[0] + 1e-9, ref = s.logic.backOffRefTicks();
            if (tb < 0.1) {                                  // reversing
                i.idxTicks = ref - 5;
                i.idxVel = -300;
                i.idxSent = -0.2;
            } else if (tb < 0.3) {                           // stalled, still powered
                i.idxTicks = ref - 10;
                i.idxVel = 0;
                i.idxSent = -0.2;
            } else if (tb < 0.8) {                           // the guard is OFF (retry pending): no power applied
                i.idxTicks = ref - 10;
                i.idxVel = 0;
                i.idxSent = 0;
            } else if (tb < 0.9) {                           // the retry: reversing again
                i.idxTicks = ref - 25;
                i.idxVel = -300;
                i.idxSent = -0.2;
            } else {                                         // there (0.4 s of powered reverse, < 1.2 s overall)
                i.idxTicks = ref - 45;
                i.idxVel = 0;
                i.idxSent = -0.2;
            }
        };
        s.tap("x");
        s.runUntil(6, () -> s.logic.gate() == DriverMapLogic.Gate.OPEN || s.logic.gate() == DriverMapLogic.Gate.FAULT);
        assertEquals("no false BACK-OFF fault " + s.gateLog, DriverMapLogic.Gate.OPEN, s.logic.gate());
    }

    /** #2: 200 ms updates, RB held, the indexer never moves: FEED STUCK after ~1 s of feeding (<= 1 s + one loop) */
    @Test
    public void feedStuckUsesRealTime() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        assertTrue(s.aimAndOpen(6));
        double[] frozen = {Double.NaN}, firstFeedT = {Double.NaN};
        s.extra = i -> {
            if (!Double.isNaN(frozen[0])) {
                i.idxTicks = frozen[0];                      // stationary: a jam
                i.idxVel = 0;
            }
        };
        s.beforeSim = o -> {
            if (o.indexer > 0 && s.logic.gate() == DriverMapLogic.Gate.OPEN && Double.isNaN(firstFeedT[0])) {
                firstFeedT[0] = s.in.t;
                frozen[0] = s.in.idxTicks;
            }
            s.sim.dt = Double.isNaN(firstFeedT[0]) ? 0.02 : 0.2;
        };
        s.in.rb = true;
        assertTrue(s.runUntil(6, () -> s.logic.gate() == DriverMapLogic.Gate.FAULT_CLOSING
                || s.logic.gate() == DriverMapLogic.Gate.FAULT));
        assertTrue(s.logic.gateFault(), s.logic.gateFault().startsWith("FEED STUCK"));
        double after = s.in.t - firstFeedT[0];
        // the clock starts on the update after the first feed command (its interval): 1 s + that loop + one loop
        assertTrue("FEED STUCK " + after + " s after the feed started", after <= 1.0 + 0.2 + 0.2 + 1e-6);
    }

    /** #2: a pause in the feeding (7 Dec: LB held during SHOOT ALL) does not count toward FEED STUCK */
    @Test
    public void pausedFeedingDoesNotCount() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        assertTrue(s.aimAndOpen(6));
        double[] frozen = {Double.NaN};
        s.extra = i -> {
            if (!Double.isNaN(frozen[0])) {
                i.idxTicks = frozen[0];
                i.idxVel = 0;
            }
        };
        frozen[0] = s.sim.idxTicks;
        s.in.rb = true;
        s.run(0.7);
        s.in.rb = false;
        s.in.lb = true;                                      // paused
        s.run(0.4);
        assertFalse(String.valueOf(s.logic.gateFault()), s.logic.gate() == DriverMapLogic.Gate.FAULT_CLOSING);
        s.in.lb = false;
        s.run(0.7);                                          // 0.7 + 0.7 s of feeding, but not in a row
        assertFalse("no FEED STUCK across the pause: " + s.logic.gateFault(),
                String.valueOf(s.logic.gateFault()).startsWith("FEED STUCK"));
    }

    /** #2: the first-dip deadline (0.4 s of kicker running with a ball at the kicker) at 200 ms updates */
    @Test
    public void theFirstDipDeadlineUsesRealTime() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.balls.add(0.0);
        s.in.rb = true;                                      // store: the stack stalls at the kicker
        assertTrue(s.runUntil(4, () -> s.warning("stack packed")));
        s.in.rb = false;
        s.step();
        s.sim.blockerStuck = true;                           // no ball can leave: no dip
        s.tap("x");
        s.in.rb = true;
        // run until the kicker runs with the ball reachable (not backed off) and the first dip pending
        assertTrue(s.runUntil(6, () -> s.logic.gate() == DriverMapLogic.Gate.OPEN && s.out.kicker != 0
                && !(Boolean) field(s.logic, "backedOff") && (Boolean) field(s.logic, "firstDipPending")));
        double t0 = s.in.t;
        s.beforeSim = o -> s.sim.dt = 0.2;
        assertTrue(s.runUntil(4, () -> s.logic.gate() != DriverMapLogic.Gate.OPEN));
        double after = s.in.t - t0;
        assertTrue("left OPEN (retry) " + after + " s after the kicker started", after <= 0.4 + 0.2 + 0.2 + 1e-6);
    }
}
