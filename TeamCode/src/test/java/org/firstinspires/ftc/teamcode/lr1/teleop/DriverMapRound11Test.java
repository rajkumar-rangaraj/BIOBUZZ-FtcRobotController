package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** review round 11: one test per bug (each failed before its fix) */
public class DriverMapRound11Test {
    /** #1: a ball reaching the intake late in the STACK EMPTY window: never pulled in, or never called "empty" */
    @Test
    public void aLateBallAtTheIntakeIsNeverInsideAnEmptyStack() {
        for (double k : new double[]{0.5, 1.0, 2.5}) {
            DriverMapHarness s = new DriverMapHarness();
            s.preload(1);
            s.tap("x");
            s.in.rb = true;
            assertTrue(s.runUntil(8, () -> s.sim.fired == 1));
            double pitchTicks = s.cfg.ballPitchMm * s.cfg.indexerTicksPerMm;
            assertTrue(s.runUntil(6, () -> s.logic.emptyCreditTicks() >= k * pitchTicks));
            s.sim.mouth.add(s.sim.t);                        // a ball rolls up to the intake now
            boolean[] bad = {false};
            s.runUntil(6, () -> {
                boolean inside = !s.sim.balls.isEmpty() || s.sim.gripped || s.sim.atNip;
                bad[0] |= inside && !s.logic.stackMaybeLoaded();
                return false;
            });
            assertFalse("k " + k + ": STACK EMPTY with a ball inside", bad[0]);
            assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
        }
    }

    /**
     * #2: a robot WITHOUT rollers: the roller wait cannot be met - it counts as met, STACK EMPTY still comes. (Round 14:
     * FAULTED rollers keep the wait unmet - a ball may be stuck in their grip; DriverMapRound14Test.)
     */
    @Test
    public void withoutRollersStackEmptyStillComes() {
        DriverMapHarness s = new DriverMapHarness();
        s.extra = i -> i.hasRollers = false;
        s.preload(1);
        s.tap("x");
        s.in.rb = true;
        assertTrue(s.runUntil(8, () -> s.sim.fired == 1));
        assertTrue(s.runUntil(6, () -> !s.logic.stackMaybeLoaded()));
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    /** seconds from the RB press (blocker open) until the first STACK EMPTY credit, and the travel meanwhile */
    private static double[] creditDelay(double gripToNipS) {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();                                      // round 19: learned rollers (no learning pull)
        s.cfg.gripToNipS = gripToNipS;
        assertTrue(s.aimAndOpen(6));
        double t0 = s.sim.t, ticks0 = s.sim.idxTicks;
        s.in.rb = true;
        assertTrue(s.runUntil(4, () -> s.logic.emptyCreditTicks() > 0));
        return new double[]{s.sim.t - t0, s.sim.idxTicks - ticks0, s.logic.rollerDwellS()};
    }

    /** #3 (round 10 dwell): forward travel earns no credit before the rollers ran gripToNipS, then it does */
    @Test
    public void forwardTravelEarnsNoCreditBeforeTheRollerDwell() {
        double[] withDwell = creditDelay(0.3), none = creditDelay(0);
        assertTrue("travel " + withDwell[1] + " ticks before any credit", withDwell[1] >= 100);
        assertTrue("credit starts later with the dwell: " + withDwell[0] + " vs " + none[0],
                withDwell[0] > none[0]);
        // (round 30: the dwell may also be earned while the stack returns from its back-off - real rolling) the
        // first credit comes only once the rollers rolled in the full gripToNipS
        assertTrue("dwell at the first credit " + withDwell[2], withDwell[2] >= 0.3 - 1e-9);
    }
}
