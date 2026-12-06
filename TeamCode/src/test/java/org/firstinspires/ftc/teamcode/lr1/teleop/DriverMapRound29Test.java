package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * review round 29: inward dwell credited by the readings' own read stamps (a stalled loop after the shutoff adds
 * nothing); STACK EMPTY deferred while the pull's tail is unresolved
 */
public class DriverMapRound29Test {
    /**
     * #1: RB held, the gentle pull switches itself off, and THAT loop stalls 150 ms (the last powered reading arrives
     * after it): the dwell after the shutoff grows by at most that reading's own interval, never by the stall
     */
    @Test
    public void aStalledLoopAfterTheShutoffAddsNoDwell() {
        for (double stall : new double[]{0.08, 0.15}) {
            DriverMapHarness s = new DriverMapHarness();
            s.shootEmpty();
            assertTrue(s.aimAndOpen(6));
            boolean[] on = {false}, stalled = {false};
            double[] atOff = {Double.NaN};
            s.beforeSim = o -> {
                s.sim.dt = 0.02;
                if (o.rollers > 0) {
                    on[0] = true;
                } else if (on[0] && !stalled[0]) {
                    stalled[0] = true;                       // switched off this loop - and this loop stalls
                    atOff[0] = s.logic.rollerDwellS();
                    s.sim.dt = stall;
                }
            };
            s.in.rb = true;
            s.runUntil(6, () -> stalled[0]);
            s.run(0.3);
            assertTrue(stalled[0]);
            double added = s.logic.rollerDwellS() - atOff[0];
            assertTrue("stall " + stall + ": + " + added + " s after the shutoff", added <= 0.02 + 1e-6);
        }
    }

    /** #2: the paired speed is dropped on exactly the loop the STACK EMPTY distance is crossed: no CLOSING then */
    @Test
    public void anUnresolvedTailDefersStackEmpty() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        s.cfg.gripToNipS = 0.2;
        s.sim.balls.clear();
        assertTrue(s.aimAndOpen(6));
        int[] dropped = {0};
        boolean[] crossing = {false};
        double[] crossT = {Double.NaN};
        s.extra = i -> {
            if (i.rollerAmpsPower > 0 && dropped[0] < 4) {
                i.rollerSampleVel = Double.NaN;              // the first readings: unjudged (clean dwell lags)
                dropped[0]++;
                return;
            }
            double max = s.logic.emptyMaxTicks();
            if (Double.isNaN(crossT[0]) && Double.isFinite(max) && i.idxTicks > max
                    && s.logic.emptyCreditTicks() + (i.idxTicks - max) >= s.logic.emptyTravelTicks()) {
                crossT[0] = i.t;
                if (i.rollerAmpsPower > 0) {
                    i.rollerSampleVel = Double.NaN;          // unjudged on the threshold loop itself
                    crossing[0] = true;
                }
                if (Double.isNaN(i.rollerAmps)) {
                    i.rollerAmps = 0.5;                      // make it a powered reading if the rollers were off
                    i.rollerAmpsPower = s.cfg.feedRollerPower;
                    i.rollerAmpsCmd = s.cfg.feedRollerPower;
                    i.rollerSampleVel = Double.NaN;
                    crossing[0] = true;
                }
            }
        };
        s.in.rb = true;
        DriverMapLogic.Gate[] atCross = {null};
        s.runUntil(8, () -> {
            if (!Double.isNaN(crossT[0]) && atCross[0] == null) {
                atCross[0] = s.logic.gate();
                return true;
            }
            return false;
        });
        assertTrue("the threshold loop was reached", crossing[0]);
        assertEquals("no CLOSING on the threshold loop", DriverMapLogic.Gate.OPEN, atCross[0]);
        assertTrue("maybe loaded", s.logic.stackMaybeLoaded());
        s.run(0.1);
        assertEquals("the volley continues", DriverMapLogic.Gate.OPEN, s.logic.gate());
    }
}
