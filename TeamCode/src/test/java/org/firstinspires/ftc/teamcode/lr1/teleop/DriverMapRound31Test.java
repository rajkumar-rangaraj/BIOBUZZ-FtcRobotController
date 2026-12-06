package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

/**
 * review round 31: stillness before reusing a saved back-off; roller dwell only from intervals inside the current
 * window; a START chord is no RB release
 */
public class DriverMapRound31Test {
    /** #1: back-off saved, gate fails, RB pressed 0 / 40 / 80 ms after readiness returns: clearance >= 35 in OPENING */
    @Test
    public void aSavedBackOffWaitsForAStillStack() {
        for (int lag : new int[]{1, 2}) {
            for (double rbAfter : new double[]{0.0, 0.04, 0.08}) {
                String at = "lag " + lag + " RB " + rbAfter;
                DriverMapHarness s = new DriverMapHarness();
                s.sim.idxLagLoops = lag;
                s.cfg.leadEnabled = false;
                s.cfg.releaseLeadS = 0;
                s.preload(2);
                boolean[] bad = {false}, once = {false};
                s.extra = i -> {
                    if (!once[0] && s.logic.gate() == DriverMapLogic.Gate.BACK_OFF
                            && s.logic.backOffRefTicks() - i.idxTicks >= 30) {
                        bad[0] = true;
                        once[0] = true;
                    }
                    if (bad[0]) {
                        i.vy = 40;
                    }
                };
                s.tap("x");
                assertTrue(at, s.runUntil(6, () -> once[0]));
                assertTrue(at, s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
                s.run(0.3);
                double ref = s.logic.backOffRefTicks();
                bad[0] = false;                              // readiness returns ...
                s.run(rbAfter);
                s.in.rb = true;                              // ... and RB is pressed
                double[] minClear = {Double.POSITIVE_INFINITY};
                boolean[] opened = {false};
                s.runUntil(4, () -> {
                    DriverMapLogic.Gate g = s.logic.gate();
                    if (g == DriverMapLogic.Gate.OPENING || s.out.blockerRetract) {
                        opened[0] = true;
                        minClear[0] = Math.min(minClear[0], s.logic.backOffRefTicks() - s.sim.idxTicks);
                    }
                    return g == DriverMapLogic.Gate.OPEN;
                });
                assertTrue(at + " opened " + s.gateLog, opened[0]);
                assertTrue(at + ": clearance " + minClear[0] + " (ref was " + ref + ")",
                        minClear[0] >= LR1Config.INDEXER_BACKOFF_TICKS - 5 - 1e-9);
            }
        }
    }

    /** #2: an RT tap during the gentle pull: the new window's dwell comes only from inward time after the reset */
    @Test
    public void anRtTapStartsTheDwellFromZero() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        assertTrue(s.aimAndOpen(6));
        s.in.rb = true;
        assertTrue(s.runUntil(3, () -> s.logic.rollerDwellS() >= 0.1));
        s.in.rt = 1;                                         // RT tap: a new window
        s.step();
        s.in.rt = 0;
        double freeIn = 0.5 * s.cfg.feedRollerPower * LR1Config.freeTicksPerS(LR1Config.ROLLERS);
        double[] inward = {0};
        boolean reached = s.runUntil(3, () -> {
            if (Math.abs(s.sim.rollerSent - s.cfg.feedRollerPower) < 1e-9 && s.sim.rollerVel >= freeIn) {
                inward[0] += s.sim.dt;
            }
            return s.logic.rollerDwellS() >= s.cfg.gripToNipS - 1e-9;
        });
        assertTrue(reached);
        // the dwell is earned from readings whose interval started after the reset - and each reading arrives one loop
        // late - so the rollers rolled in at least gripToNipS + one loop since the tap (crediting pre-tap readings: less)
        assertTrue("gentle inward time after the RT tap " + inward[0], inward[0] >= s.cfg.gripToNipS + 0.02 - 1e-9);
    }

    /** #3: RB held through STACK EMPTY, a START press / release while RB stays held: still no storage feed */
    @Test
    public void aStartChordIsNoRbRelease() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        s.preload(1);
        assertTrue(s.aimAndOpen(6));
        s.in.rb = true;
        assertTrue(s.runUntil(6, () -> s.warning("STACK EMPTY")));
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        s.run(0.5);
        s.in.start = true;                                   // START (RB still held)
        s.run(0.2);
        s.in.start = false;
        boolean[] fed = {false};
        for (int k = 0; k < 50; k++) {
            s.step();
            fed[0] |= s.out.indexer > 0;
        }
        assertFalse("storage feed after a START chord", fed[0]);
        assertFalse(s.logic.stackMaybeLoaded());
        assertEquals(0, s.out.indexer, 1e-9);
    }
}
