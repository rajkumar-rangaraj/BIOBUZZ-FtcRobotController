package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** review round 6: one test per bug (each failed before its fix) */
public class DriverMapRound6Test {
    private static void noFault(DriverMapHarness s, String at) {
        assertEquals(at + " " + s.gateLog, "", s.logic.gateFault());
        assertTrue(at + " " + s.sim.violations, s.sim.violations.isEmpty());
    }

    /** #1a: LB, shoot one, B, LB again, X + RB: every ball fires, no stale "no progress" fault */
    @Test
    public void twoLbSessionsShootEverything() {
        for (int k = 0; k < 2; k++) {
            DriverMapHarness s = new DriverMapHarness();
            if (k == 1) {
                s.sim.idxAccelTauS = 0.35;
                s.sim.idxLagLoops = 2;
            }
            String at = k == 0 ? "default" : "lag 2 / tau 0.35";
            s.preload(3);
            s.in.lb = true;
            s.run(1.0);
            s.in.lb = false;
            s.run(0.4);
            s.tap("x");
            s.in.rb = true;
            assertTrue(at + " first " + s.logic.gateFault() + s.gateLog, s.runUntil(10, () -> s.sim.fired >= 1));
            s.in.rb = false;
            s.tap("b");
            assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
            s.run(0.4);
            s.in.lb = true;
            s.run(1.0);
            s.in.lb = false;
            s.run(0.4);
            s.tap("x");
            s.in.rb = true;
            boolean all = s.runUntil(12, () -> s.sim.fired == 3);
            assertTrue(at + " fired " + s.sim.fired + " " + s.logic.gateFault() + " " + s.gateLog, all);
            noFault(s, at);
        }
    }

    /** #1a': LB, a short feed that does NOT get the stack back up, B, LB again (lower), X + RB: no stale progress state */
    @Test
    public void aSecondLbBelowAnUnfinishedReturnStillShoots() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(3);
        s.in.lb = true;
        s.run(1.5);
        s.in.lb = false;
        s.run(0.4);
        s.tap("x");
        s.in.rb = true;
        assertTrue(s.runUntil(6, () -> s.logic.gate() == DriverMapLogic.Gate.OPEN));
        s.run(0.4);                                          // part of the way back up, nothing fired
        assertEquals(0, s.sim.fired);
        s.in.rb = false;
        s.tap("b");
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        s.run(0.4);
        s.in.lb = true;
        s.run(1.5);                                          // well below the first session's best
        s.in.lb = false;
        s.run(0.4);
        s.tap("x");
        s.in.rb = true;
        boolean all = s.runUntil(14, () -> s.sim.fired == 3);
        assertTrue("fired " + s.sim.fired + " " + s.logic.gateFault() + " " + s.gateLog, all);
        noFault(s, "second LB");
    }

    /** #1b: a jam = FEED STUCK; jam removed, Y, X + RB: it feeds and shoots (no immediate re-fault from old timers) */
    @Test
    public void afterAClearedFeedStuckItShootsAgain() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.balls.add(0.0);
        s.in.rb = true;
        assertTrue(s.runUntil(4, () -> s.warning("stack packed")));
        s.in.rb = false;
        s.run(0.3);
        s.in.lb = true;
        s.run(2.0);
        s.in.lb = false;
        s.run(0.3);
        s.sim.idxForwardLimit = s.sim.idxTicks + 100;
        s.tap("x");
        s.in.rb = true;
        assertTrue(s.runUntil(10, () -> s.logic.gateFault().startsWith("FEED STUCK")));
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.FAULT));
        s.sim.idxForwardLimit = Double.NaN;                  // the jam is cleared by hand
        s.in.rb = false;
        s.step();
        s.tap("y");
        assertEquals("", s.logic.gateFault());
        s.tap("x");
        s.in.rb = true;
        boolean shot = s.runUntil(12, () -> s.sim.fired == 1);
        assertTrue(s.logic.gateFault() + " " + s.gateLog, shot);
        noFault(s, "after Y");
    }

    /** #2: the cap (1.2 s, no reverse motion seen) has expired: a late sample with 40 ticks must not complete it */
    @Test
    public void anExpiredBackOffFaultsEvenIfTheLateSampleShowsTheTravel() {
        for (int mode = 0; mode < 2; mode++) {
            DriverMapHarness s = new DriverMapHarness();
            s.preload(2);
            double[] ref = {Double.NaN};
            int[] n = {0};
            boolean reverseTimeout = mode == 1;
            // one long loop skips across the deadline and brings the whole travel in the same sample:
            // mode 0: no motion at all, 1.16 s + a 60 ms loop = 1.22 s (past the 1.2 s cap), then -50 ticks
            // mode 1: reverse speed seen at once, 0.48 s + a 40 ms loop = 0.52 s (past the 0.5 s timeout), then -50 ticks
            int jumpAt = reverseTimeout ? 25 : 59;
            double skip = reverseTimeout ? 0.04 : 0.06;
            s.extra = i -> {
                if (s.logic.gate() != DriverMapLogic.Gate.BACK_OFF) {
                    return;
                }
                n[0]++;
                if (Double.isNaN(ref[0])) {
                    ref[0] = i.idxTicks;
                }
                if (n[0] == jumpAt) {
                    s.sim.t += skip;                         // a slow loop: time jumps, the sim stays monotonic
                    i.t = s.sim.t;
                }
                i.idxTicks = n[0] >= jumpAt ? ref[0] - 50 : ref[0];
                i.idxVel = reverseTimeout ? -300 : 0;
            };
            s.tap("x");
            assertTrue(s.runUntil(6, () -> s.logic.gate() == DriverMapLogic.Gate.FAULT
                    || s.logic.gate() == DriverMapLogic.Gate.OPENING));
            assertEquals("mode " + mode + " " + s.gateLog, DriverMapLogic.Gate.FAULT, s.logic.gate());
            assertTrue(s.logic.gateFault().startsWith("BACK-OFF"));
            assertFalse(s.out.blockerRetract);
        }
    }

    /** #3: no automatic back-off while LB is held; after the release it waits for the stack to be still, then shoots */
    @Test
    public void noBackOffWhileLbRunsAndItWaitsForStillnessAfterTheRelease() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(2);
        s.tap("x");
        s.in.lb = true;
        boolean[] backedOffDuringLb = {false};
        s.runUntil(1.5, () -> {
            backedOffDuringLb[0] |= s.logic.gate() != DriverMapLogic.Gate.CLOSED;
            return false;
        });
        assertFalse("no back-off while LB reverses " + s.gateLog, backedOffDuringLb[0]);
        s.in.lb = false;
        double released = s.sim.t;
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.BACK_OFF));
        assertTrue("back-off only once still (or 0.4 s): |v| " + s.in.idxVel + " after " + (s.sim.t - released),
                Math.abs(s.in.idxVel) <= s.cfg.packStallTicksPerS || s.sim.t - released >= 0.4);
        s.in.rb = true;
        boolean shot = s.runUntil(12, () -> s.sim.fired == 2);
        assertTrue(s.logic.gateFault() + " " + s.gateLog, shot);
        noFault(s, "after LB");
    }
}
