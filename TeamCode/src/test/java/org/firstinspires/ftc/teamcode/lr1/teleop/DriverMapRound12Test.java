package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

/** review round 12: sensor-based grips (roller current step + speed dip); one test per bug, each failed before */
public class DriverMapRound12Test {
    private static boolean ballInside(DriverMapHarness s) {
        return !s.sim.balls.isEmpty() || s.sim.gripped || s.sim.atNip;
    }

    /** #1: a ball reaching the intake at any moment of the gentle pull is never inside an "empty" robot */
    @Test
    public void aGripDuringTheGentlePullIsSeenAndFedIn() {
        for (int lag : new int[]{1, 4}) {
            for (double tau : new double[]{0.1, 0.5}) {
                // pass 1 (no ball): when does the gentle pull end? It started gripToNipS before that
                DriverMapHarness p = new DriverMapHarness();
                p.sim.idxLagLoops = lag;
                p.sim.idxAccelTauS = tau;
                p.sim.balls.clear();
                assertTrue(p.aimAndOpen(6));
                p.in.rb = true;
                p.step();
                assertTrue(p.out.rollers > 0);
                assertTrue(p.runUntil(3, () -> p.out.rollers == 0));
                double pullStart = p.sim.t - p.cfg.gripToNipS;
                for (double r : new double[]{0.05, 0.10, 0.15, 0.20, 0.25, 0.28}) {
                    // pass 2, the same run (the sim is deterministic) with a ball at the intake at pull time r
                    DriverMapHarness s = new DriverMapHarness();
                    s.sim.idxLagLoops = lag;
                    s.sim.idxAccelTauS = tau;
                    s.sim.balls.clear();
                    assertTrue(s.aimAndOpen(6));
                    s.sim.mouth.add(pullStart + r);
                    s.in.rb = true;
                    boolean[] bad = {false};
                    s.runUntil(10, () -> {
                        bad[0] |= ballInside(s) && !s.logic.stackMaybeLoaded();
                        return false;
                    });
                    String at = "lag " + lag + " tau " + tau + " r " + r;
                    assertFalse(at + ": STACK EMPTY with a ball inside (fired " + s.sim.fired + ")", bad[0]);
                    assertTrue(at + " " + s.sim.violations, s.sim.violations.isEmpty());
                }
            }
        }
    }

    /** #2: after STACK EMPTY, a short RB with the blocker open grips a ball: it counts as inside (no scoop deploy) */
    @Test
    public void aBallGrippedByAShortRbAfterEmptyBlocksTheScoop() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        assertFalse(s.logic.stackMaybeLoaded());
        assertTrue(s.aimAndOpen(6));
        s.sim.mouth.add(s.sim.t);
        s.in.rb = true;
        s.run(0.12);
        s.in.rb = false;
        s.step();
        assertTrue("the ball was gripped", s.sim.gripped || s.sim.atNip || !s.sim.balls.isEmpty());
        s.tap("b");
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        assertTrue(s.logic.stackMaybeLoaded());
        s.tap("a");
        assertTrue("the scoop warns", s.logic.lastButton().contains("balls may be inside"));
    }

    /** #3: a ball in the grip, the rollers fault (credit grows), they recover: the old credit must not count */
    @Test
    public void creditFromAFaultedRollerTimeDoesNotSurviveItsRecovery() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.mouth.add(s.sim.t + 0.02);
        s.in.rt = 1;
        s.run(0.12);
        s.in.rt = 0;
        s.step();
        assertTrue(s.sim.gripped);
        boolean[] fault = {false};
        s.extra = i -> i.rollerFault = fault[0] ? "ROLLER JAM: stall" : null;
        assertTrue(s.aimAndOpen(6));
        fault[0] = true;                                     // (8 Dec: a roller JAM no longer lets the gate open)
        s.in.rb = true;
        s.run(2.0);                                          // round 14: no credit at all while the rollers are faulted
        assertEquals(0, s.logic.emptyCreditTicks(), 0);
        assertTrue(s.logic.stackMaybeLoaded());
        fault[0] = false;                                    // the rollers work again (guard cleared)
        boolean[] bad = {false};
        s.runUntil(8, () -> {
            bad[0] |= ballInside(s) && !s.logic.stackMaybeLoaded();
            return false;
        });
        assertFalse("STACK EMPTY with a ball inside (fired " + s.sim.fired + ")", bad[0]);
    }

    /** #4: B while LB is held, X again at once: no reopen (backed-off shortcut) while LB runs; afterwards it reopens */
    @Test
    public void noReopenWhileLbIsHeld() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(2);
        assertTrue(s.aimAndOpen(6));                         // no RB: still backed off
        s.in.lb = true;
        s.tap("b");
        s.tap("x");
        boolean[] reopened = {false};
        s.runUntil(2.0, () -> {
            reopened[0] |= s.logic.gate() == DriverMapLogic.Gate.OPENING
                    || s.logic.gate() == DriverMapLogic.Gate.BACK_OFF;
            return false;
        });
        assertFalse("no reopen while LB is held " + s.gateLog, reopened[0]);
        s.in.lb = false;
        assertTrue(s.gateLog.toString(), s.runUntil(4, () -> s.logic.gate() == DriverMapLogic.Gate.OPEN));
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }
}
