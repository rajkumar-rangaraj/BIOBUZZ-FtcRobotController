package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** review round 4: one test per bug (each failed before its fix); the harness runs with encoder lag + motor lag */
public class DriverMapRound4Test {
    /** #1: the first BACK_OFF loop(s) read an unchanged encoder: the back-off must still complete and shoot */
    @Test
    public void unchangedEncoderSamplesOnBackOffEntryStillShoot() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(2);
        double[] frozen = {Double.NaN};
        int[] n = {0};
        s.extra = i -> {
            if (s.logic.gate() == DriverMapLogic.Gate.BACK_OFF && n[0] < 2) {
                if (Double.isNaN(frozen[0])) {
                    frozen[0] = i.idxTicks;
                }
                i.idxTicks = frozen[0];                      // two more stale samples on top of the one-loop lag
                n[0]++;
            }
        };
        s.tap("x");
        s.in.rb = true;
        boolean shot = s.runUntil(6, () -> s.sim.fired >= 1);
        assertTrue(s.logic.gateFault() + " " + s.gateLog, shot);
        assertTrue(s.logic.gateFault(), s.logic.gateFault().isEmpty());
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    /** #2a: open (no RB), B, LB 2 s, aim again, RB: a fresh back-off - no FEED STUCK against the old reference */
    @Test
    public void lbAfterAnOpenBlockerStartsAFreshBackOff() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(3);
        assertTrue(s.aimAndOpen(5));
        s.tap("b");
        assertTrue(s.runUntil(2, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        s.run(0.4);
        s.in.lb = true;
        s.run(2.0);
        s.in.lb = false;
        s.run(0.3);
        s.tap("x");
        s.in.rb = true;
        boolean[] emptyEarly = {false};
        boolean all = s.runUntil(10, () -> {
            emptyEarly[0] |= s.warning("STACK EMPTY") && s.sim.fired < 3;
            return s.sim.fired == 3;
        });
        assertTrue(s.logic.gateFault() + " " + s.gateLog + " fired " + s.sim.fired, all);
        assertFalse("no FEED STUCK: " + s.logic.gateFault(), s.logic.gateFault().startsWith("FEED STUCK"));
        assertFalse("never 'empty' while balls are still coming", emptyEarly[0]);
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    /** #2b: a packed ball LB'd back to the intake, then X + RB: no stale first-dip demand (no BLOCKER?) */
    @Test
    public void aPackedBallReversedAwayIsNoLongerExpectedAtTheKicker() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.balls.add(0.0);
        s.in.rb = true;
        assertTrue(s.runUntil(4, () -> s.warning("stack packed")));
        s.in.rb = false;
        s.run(0.3);
        s.in.lb = true;
        s.run(2.0);                                          // back down to the intake
        s.in.lb = false;
        s.run(0.3);
        s.tap("x");
        s.in.rb = true;
        boolean[] emptyEarly = {false};
        boolean shot = s.runUntil(10, () -> {
            emptyEarly[0] |= s.warning("STACK EMPTY") && s.sim.fired < 1;
            return s.sim.fired == 1;
        });
        assertTrue(s.logic.gateFault() + " " + s.gateLog, shot);
        assertEquals("", s.logic.gateFault());
        assertFalse("never 'empty' while the ball is still coming", emptyEarly[0]);
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }
}
