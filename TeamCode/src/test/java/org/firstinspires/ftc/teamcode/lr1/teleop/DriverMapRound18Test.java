package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * review round 18: roller levels learned from CLEAN pulls (provisional, then confirmed by a second agreeing pull),
 * settle judged on window means (robust to sensor noise), no STACK EMPTY "empty" until the rollers are learned,
 * short taps / power steps judged against the confirmed level, RB held through STACK EMPTY; the harness sim now has
 * speed + current noise and a spin-up current spike
 */
public class DriverMapRound18Test {
    /** one opening with no balls: RB held for holdS (one gentle pull), B, closed again */
    private static void emptyPull(DriverMapHarness s, double holdS) {
        assertTrue(s.aimAndOpen(6));
        s.in.rb = true;
        s.run(holdS);
        s.in.rb = false;
        s.tap("b");
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        s.run(0.3);
    }

    /** #1 + #2: under 5 % speed / 0.08 A current noise two clean gentle pulls give a confirmed level */
    @Test
    public void noisyCleanPullsAreLearnedAfterTwoPulls() {
        for (long seed = 1; seed <= 5; seed++) {
            DriverMapHarness s = new DriverMapHarness();
            s.sim.rng.setSeed(seed);
            s.sim.rollerSpeedNoise = 0.05;
            s.sim.rollerAmpsNoise = 0.08;
            s.sim.balls.clear();
            emptyPull(s, 0.6);
            assertTrue("seed " + seed + ": a provisional level after one pull",
                    Double.isFinite(s.logic.rollerLevelAmps(0.3)));
            emptyPull(s, 0.6);
            assertTrue("seed " + seed + ": confirmed after two", s.logic.rollerLevelConfirmed(0.3));
            assertEquals(0.2 + 0.3, s.logic.rollerLevelAmps(0.3), 0.08);
        }
    }

    /** #3: cold start, a ball pressing the rollers from the first reading: no false empty, no poisoned reference */
    @Test
    public void coldStartWithABallPressingTheRollers() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(1);
        s.sim.rollerLoad = true;                             // pressing from the very first reading
        assertTrue(s.aimAndOpen(6));
        s.in.rb = true;
        assertTrue(s.runUntil(4, () -> s.sim.fired >= 1));
        s.run(3);                                            // well past the STACK EMPTY distance
        assertTrue("no 'empty' before the rollers are learned", s.logic.stackMaybeLoaded());
        assertTrue(s.warning("ROLLERS LEARNING"));
        s.in.rb = false;
        s.tap("b");
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        s.sim.rollerLoad = false;                            // the ball is taken out
        s.shootEmpty();                                      // clean pulls: learned, then "empty"
        assertTrue(s.logic.rollerLevelConfirmed(0.3));
        assertTrue("the reference is the free level, not the loaded one",
                s.logic.rollerLevelAmps(0.3) < 0.2 + 0.3 + s.sim.rollerLoadAmps - 0.2);
        assertFalse(s.warning("ROLLERS LEARNING"));
    }

    /** #4: an unloaded 20 ms RB tap after an empty volley: still "empty" */
    @Test
    public void anUnloadedShortTapStaysEmpty() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        assertTrue(s.aimAndOpen(6));
        assertFalse(s.logic.stackMaybeLoaded());
        s.in.rb = true;
        s.run(0.02);
        s.in.rb = false;
        s.run(0.4);
        assertFalse(s.logic.stackMaybeLoaded());
    }

    /** #4: a 40 ms tap whose final reading (+0.6 A) arrives 140 ms late: maybe loaded */
    @Test
    public void aShortTapWithALateHighFinalReadingIsMaybeLoaded() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        assertTrue(s.aimAndOpen(6));
        assertFalse(s.logic.stackMaybeLoaded());
        double level = s.logic.rollerLevelAmps(0.3);
        boolean[] done = {false};
        s.extra = i -> {
            if (!done[0] && i.rollerAmpsPower > 0 && i.rollerApplied == 0) {
                s.sim.t += 0.14;
                i.t = s.sim.t;
                i.rollerAmps += 0.6;                         // +0.6 A over what it would read (spin-up incl.)
                done[0] = true;
            }
        };
        s.in.rb = true;
        s.run(0.04);
        s.in.rb = false;
        s.run(0.3);
        assertTrue(done[0]);
        assertTrue(s.logic.stackMaybeLoaded());
    }

    /** #5: an unloaded 0.3 -> 0.4 step with a +0.5 A pulse on its first 3 readings: no grip */
    @Test
    public void aPowerStepCurrentPulseIsNoGrip() {
        DriverMapHarness s = new DriverMapHarness();
        s.learnRtLevel();
        s.shootEmpty();
        assertTrue(s.aimAndOpen(6));
        s.in.rb = true;
        s.run(0.2);
        s.sim.rollerSpikeA = 0;                              // the pulse below IS the spin-up spike
        int before = s.logic.gripEdges();
        int[] n = {0};
        s.extra = i -> {
            if (i.rollerAmpsPower > 0.35 && n[0] < 3) {
                i.rollerAmps += 0.5;
                n[0]++;
            }
        };
        s.in.rt = 1;
        s.run(0.4);
        assertEquals(3, n[0]);
        assertEquals("no grip", before, s.logic.gripEdges());
    }

    /** #6: RB held through STACK EMPTY, the close and the settle: no storage feed, "empty" stays */
    @Test
    public void rbHeldThroughStackEmptyStaysEmpty() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        s.preload(1);
        assertTrue(s.aimAndOpen(6));
        s.in.rb = true;
        assertTrue(s.runUntil(6, () -> s.warning("STACK EMPTY")));
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        s.run(2);
        assertFalse(s.logic.stackMaybeLoaded());
        assertEquals(0, s.out.indexer, 1e-9);
        s.in.rb = false;                                    // released, aim off, pressed again: storage feed
        s.tap("b");
        s.run(0.1);
        s.in.rb = true;
        s.run(0.2);
        assertTrue(s.out.indexer > 0);
        assertTrue(s.logic.stackMaybeLoaded());
    }

    /** #7: with noise, after the levels are learned, a ball at the mouth when the pull starts is seen */
    @Test
    public void aBallAtThePullStartIsSeenWithNoise() {
        for (long seed = 1; seed <= 8; seed++) {
            DriverMapHarness s = new DriverMapHarness();
            s.sim.rng.setSeed(seed);
            s.shootEmpty();
            assertTrue(s.aimAndOpen(6));
            int before = s.logic.gripEdges();
            s.sim.mouth.add(s.sim.t);
            s.in.rb = true;
            s.run(0.3);
            assertTrue("seed " + seed, s.logic.gripEdges() > before);
            assertTrue("seed " + seed, s.logic.stackMaybeLoaded());
        }
    }
}
