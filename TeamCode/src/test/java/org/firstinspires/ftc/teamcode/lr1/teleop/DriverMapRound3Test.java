package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

/** review round 3: one test per bug (each failed before its fix) */
public class DriverMapRound3Test {
    /** #3: a one-loop pose dropout in the middle of a back-off: the stack ends <= 40 ticks (+ coast) behind */
    @Test
    public void anInterruptedBackOffOnlyReversesTheRest() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(3);
        s.tap("x");
        assertTrue(s.runUntil(5, () -> s.logic.gate() == DriverMapLogic.Gate.BACK_OFF));
        double ref = s.sim.idxTicks;                         // before the back-off moved anything
        s.step();
        s.step();
        s.sim.healthy = false;                               // one loop without a pose: the back-off is aborted
        s.step();
        s.sim.healthy = true;
        double[] min = {s.sim.idxTicks};
        assertTrue(s.runUntil(5, () -> {
            min[0] = Math.min(min[0], s.sim.idxTicks);
            return s.logic.gate() == DriverMapLogic.Gate.OPEN;
        }));
        s.run(0.5);
        min[0] = Math.min(min[0], s.sim.idxTicks);
        double coast = 35;                                   // the indexer's coast after the stop + one loop
        assertTrue("backed off " + (ref - min[0]) + " ticks " + s.gateLog,
                ref - min[0] <= LR1Config.INDEXER_BACKOFF_TICKS + coast);
    }

    /** #4: the stack cannot come back to the kicker (jam after a little travel): FEED STUCK, never "empty" */
    @Test
    public void aJammedReturnIsAFeedFaultNotAnEmptyStack() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.balls.add(0.0);
        s.in.rb = true;                                      // store: the stack packs at the kicker
        assertTrue(s.runUntil(4, () -> s.warning("stack packed")));
        s.in.rb = false;
        s.step();
        s.tap("x");
        assertTrue(s.runUntil(5, () -> s.logic.gate() == DriverMapLogic.Gate.OPEN));
        s.sim.idxForwardLimit = s.sim.idxTicks + 15;         // it comes 15 ticks forward, then stalls
        s.in.rb = true;
        s.run(4);
        assertTrue("balls are still inside", s.logic.stackMaybeLoaded());
        assertFalse(s.gateLog.toString(), s.warning("STACK EMPTY"));
        assertTrue(s.logic.gateFault(), s.logic.gateFault().startsWith("FEED STUCK"));
        assertFalse(s.out.blockerRetract);
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }
}
