package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** review round 8: one test per bug (each failed before its fix) */
public class DriverMapRound8Test {
    /**
     * #1: RB tapped (80 ms on / 40 ms off) against a jam after the first shot: the indexer does not move, so this is
     * never "empty" - stackMaybe stays. (FEED STUCK does NOT fire here either: each release restarts its 1 s window;
     * the blocker stays open until the gates / B close it.)
     */
    @Test
    public void rbTapsAgainstAJamNeverDeclareTheStackEmpty() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(3);
        s.tap("x");
        s.in.rb = true;
        assertTrue(s.runUntil(8, () -> s.sim.fired == 1));
        s.sim.idxForwardLimit = s.sim.idxTicks + 2;          // jammed right after the first ball
        boolean[] empty = {false};
        for (int i = 0; i < 40; i++) {                       // ~5 s of taps
            s.in.rb = true;
            s.runUntil(0.08, () -> {
                empty[0] |= s.warning("STACK EMPTY");
                return false;
            });
            s.in.rb = false;
            s.runUntil(0.04, () -> {
                empty[0] |= s.warning("STACK EMPTY");
                return false;
            });
        }
        assertFalse(empty[0]);
        assertTrue("balls are still inside", s.logic.stackMaybeLoaded());
        assertEquals(1, s.sim.fired);
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    /**
     * #2: a stall that is NOT at the kicker (a jam ~1 tick up with an empty stack while RB loads with the blocker
     * closed) set "ball at the kicker"; once the stack went well past that place it must not demand a first dip.
     */
    @Test
    public void aStaleBallAtTheKickerIsDroppedWhenTheStackMovesPastIt() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.idxForwardLimit = s.sim.idxTicks + 1;
        s.in.rb = true;
        assertTrue(s.runUntil(3, () -> s.warning("stack packed")));
        s.in.rb = false;
        s.run(0.3);
        assertTrue("the stall set 'ball at the kicker'", s.logic.ballAtTop());
        s.sim.idxForwardLimit = Double.NaN;                  // jam removed
        s.tap("y");
        double t0 = s.sim.t;
        s.sim.mouth.add(t0 + 0.2);
        s.sim.mouth.add(t0 + 0.6);
        s.in.rt = 1;
        s.in.rb = true;
        s.run(1.0);                                          // both balls in, well past the stall place, far below the kicker
        s.in.rt = 0;
        s.in.rb = false;
        s.run(0.3);
        assertEquals(2, s.sim.held());
        assertTrue(s.aimAndOpen(6));                         // X first (no RB: nothing stored meanwhile), then RB
        s.in.rb = true;
        boolean both = s.runUntil(10, () -> s.sim.fired == 2);
        assertTrue(s.logic.gateFault() + " " + s.gateLog + " fired " + s.sim.fired, both);
        assertEquals("", s.logic.gateFault());
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }
}
