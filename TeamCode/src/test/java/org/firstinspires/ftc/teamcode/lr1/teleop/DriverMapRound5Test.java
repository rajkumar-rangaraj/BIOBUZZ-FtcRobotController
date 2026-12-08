package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * review round 5: slower indexer motors (spin-up 0.25 / 0.35 s) and a reading two loops old must still shoot without a
 * fault; a jam between the back-off reference and where LB took the stack from is FEED STUCK. Each failed before.
 */
public class DriverMapRound5Test {
    private static final double[] TAUS = {0.25, 0.35};

    private static DriverMapHarness slow(double tau) {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.idxAccelTauS = tau;
        s.sim.idxLagLoops = 2;                               // +1 loop on top of the normal one-loop lag
        return s;
    }

    private static void noFault(DriverMapHarness s, String at) {
        assertEquals(at + " " + s.gateLog, "", s.logic.gateFault());
        assertTrue(at + " " + s.sim.violations, s.sim.violations.isEmpty());
    }

    @Test
    public void preloadedStackShootsWithASlowIndexer() {
        for (double tau : TAUS) {
            DriverMapHarness s = slow(tau);
            s.preload(3);
            s.tap("x");
            s.in.rb = true;
            boolean all = s.runUntil(10, () -> s.sim.fired == 3);
            assertTrue("tau " + tau + " fired " + s.sim.fired + " " + s.logic.gateFault() + " " + s.gateLog, all);
            noFault(s, "tau " + tau);
        }
    }

    /** S5: RB held, the stack still rising at load power when the gates pass - no false BACK-OFF fault */
    @Test
    public void stackStillRisingWithRbHeldShootsWithASlowIndexer() {
        for (double tau : TAUS) {
            DriverMapHarness s = slow(tau);
            s.sim.balls.add(0.0);
            s.sim.balls.add(-s.cfg.ballPitchMm);
            s.in.rb = true;
            s.run(0.4);                                      // rising
            s.tap("x");
            s.in.rb = false;                                 // 7 Dec review: a volley needs a fresh RB press
            s.step();
            s.in.rb = true;
            boolean all = s.runUntil(10, () -> s.sim.fired == 2);
            assertTrue("tau " + tau + " fired " + s.sim.fired + " " + s.logic.gateFault() + " " + s.gateLog, all);
            noFault(s, "tau " + tau);
        }
    }

    @Test
    public void lbReverseScenariosShootWithASlowIndexer() {
        for (double tau : TAUS) {
            // open without RB, B, LB 2 s, aim again, RB
            DriverMapHarness s = slow(tau);
            s.preload(3);
            assertTrue(s.aimAndOpen(6));
            s.tap("b");
            assertTrue(s.runUntil(2, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
            s.run(0.4);
            s.in.lb = true;
            s.run(2.0);
            s.in.lb = false;
            s.run(0.3);
            s.tap("x");
            s.in.rb = true;
            boolean all = s.runUntil(12, () -> s.sim.fired == 3);
            assertTrue("tau " + tau + " A fired " + s.sim.fired + " " + s.logic.gateFault() + " " + s.gateLog, all);
            noFault(s, "tau " + tau + " A");

            // a packed ball LB'd back to the intake, then X + RB
            DriverMapHarness p = slow(tau);
            p.sim.balls.add(0.0);
            p.in.rb = true;
            assertTrue(p.runUntil(5, () -> p.warning("stack packed")));
            p.in.rb = false;
            p.run(0.4);
            p.in.lb = true;
            p.run(2.0);
            p.in.lb = false;
            p.run(0.4);
            p.tap("x");
            p.in.rb = true;
            boolean one = p.runUntil(12, () -> p.sim.fired == 1);
            assertTrue("tau " + tau + " B fired " + p.sim.fired + " " + p.logic.gateFault() + " " + p.gateLog, one);
            noFault(p, "tau " + tau + " B");
        }
    }

    /** #3: after LB, the stack jams between the fresh back-off reference and where LB took it from: FEED STUCK */
    @Test
    public void aJamBelowWhereLbStartedIsFeedStuck() {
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
        s.sim.idxForwardLimit = s.sim.idxTicks + 100;        // well below where LB started (~1000 ticks up)
        s.tap("x");
        s.in.rb = true;
        boolean stuck = s.runUntil(10, () -> s.logic.gateFault().startsWith("FEED STUCK"));
        assertTrue(s.logic.gateFault() + " " + s.gateLog, stuck);
        assertTrue(s.runUntil(2, () -> !s.out.blockerRetract));
        assertTrue("balls still inside", s.logic.stackMaybeLoaded());
        assertFalse(s.warning("STACK EMPTY"));
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }
}
