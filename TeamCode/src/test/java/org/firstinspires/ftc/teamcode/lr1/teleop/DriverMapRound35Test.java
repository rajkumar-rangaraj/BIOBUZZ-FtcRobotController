package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

/**
 * review round 35: BACK_OFF stops reversing while it only verifies a reported clearance (no over-travel on slow
 * loops); CLOSING with no indexer speed at all BLOCKs after closeMaxWaitS
 */
public class DriverMapRound35Test {
    static final double OVER_TRAVEL_MARGIN = 20;

    /**
     * #1: the fallback BACK_OFF (stillness wait expired right after an RB pulse; readings from before the pulse for
     * two updates), then 80 ms loops while it waits for fresh readings: the reverse travel stays bounded and it opens
     * with >= 35 ticks of clearance
     */
    @Test
    public void verifyingTheClearanceDoesNotKeepReversing() {
        int fallbacks = 0;
        for (double tau : new double[]{0.05, 0.1}) {
            for (int k = 0; k <= 12; k++) {
                String at = "tau " + tau + " RB " + 0.02 * k;
                DriverMapHarness s = new DriverMapHarness();
                s.sim.idxLagLoops = 3;
                s.sim.idxAccelTauS = tau;
                s.cfg.leadEnabled = false;
                s.cfg.releaseLeadS = 0;
                s.logic.preBackOffMaxS = 0;
                s.preload(2);
                boolean[] bad = {false}, once = {false}, cmd = {false};
                int[] after = {-1};
                double[] stale = {Double.NaN};
                s.extra = i -> {
                    if (!once[0] && s.logic.gate() == DriverMapLogic.Gate.BACK_OFF
                            && s.logic.backOffRefTicks() - i.idxTicks >= 30) {
                        bad[0] = true;
                        once[0] = true;
                    }
                    if (bad[0]) {
                        i.vy = 40;
                    }
                    if (cmd[0] && (after[0] == 0 || after[0] == 1)) {
                        i.idxTicks = stale[0];
                        i.idxVel = 0;
                    }
                };
                s.tap("x");
                assertTrue(at, s.runUntil(6, () -> once[0]));
                assertTrue(at, s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
                s.run(0.3);
                bad[0] = false;
                s.run(0.02 * k);
                int logAt = s.gateLog.size();
                s.beforeSim = o -> {
                    // slow (80 ms) loops once the clearance is REPORTED while still backing off (the freshness wait)
                    s.sim.dt = s.logic.gate() == DriverMapLogic.Gate.BACK_OFF
                            && s.logic.backOffRefTicks() - s.in.idxTicks >= LR1Config.INDEXER_BACKOFF_TICKS ? 0.08 : 0.02;
                    if (o.indexer > 0 && s.logic.gate() == DriverMapLogic.Gate.CLOSED) {
                        cmd[0] = true;
                        after[0] = -1;
                        stale[0] = s.in.idxTicks;
                    } else if (cmd[0]) {
                        after[0]++;
                    }
                };
                s.storePress();                                 // 7 Dec: a STORE press (with LB), RB held
                double[] minIdx = {Double.POSITIVE_INFINITY}, minClear = {Double.POSITIVE_INFINITY};
                boolean open = s.runUntil(5, () -> {
                    s.in.rb = false;
                    DriverMapLogic.Gate g = s.logic.gate();
                    if (g == DriverMapLogic.Gate.BACK_OFF || g == DriverMapLogic.Gate.OPENING) {
                        minIdx[0] = Math.min(minIdx[0], s.sim.idxTicks);
                    }
                    if (g == DriverMapLogic.Gate.OPENING) {
                        minClear[0] = Math.min(minClear[0], s.logic.backOffRefTicks() - s.sim.idxTicks);
                    }
                    return g == DriverMapLogic.Gate.OPEN;
                });
                String afterRb = String.join(", ", s.gateLog.subList(logAt, s.gateLog.size()));
                assertTrue(at + ": reached OPEN " + s.gateLog, open);
                if (afterRb.contains("BACK_OFF")) {
                    fallbacks++;
                    // the reverse travel of THIS back-off: from where the stack was (the reference, or lower if it was
                    // still backed off) - never more than the back-off distance + a margin
                    double start = Math.min(s.logic.backOffRefTicks(), stale[0]);
                    double travel = start - minIdx[0];
                    assertTrue(at + ": reverse travel " + travel + " " + afterRb,
                            travel <= LR1Config.INDEXER_BACKOFF_TICKS + OVER_TRAVEL_MARGIN);
                    assertTrue(at + ": clearance " + minClear[0], minClear[0] >= LR1Config.INDEXER_BACKOFF_TICKS - 5 - 1e-9);
                }
            }
        }
        assertTrue("no fallback BACK_OFF ran", fallbacks > 0);
    }

    /** #2: no indexer speed at all (NaN) while closing: retracted until closeMaxWaitS, then BLOCK */
    @Test
    public void closingWithNoSpeedBlocksAfterTheMaxWait() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.balls.clear();
        assertTrue(s.aimAndOpen(6));
        s.run(0.5);
        boolean[] nan = {false};
        s.extra = i -> {
            if (nan[0]) {
                i.idxVel = Double.NaN;                       // a dead / missing encoder speed
            }
        };
        nan[0] = true;
        s.set("b", true);
        assertTrue(s.runUntil(1, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSING));
        double t0 = s.in.t;                                  // the update that entered CLOSING
        s.set("b", false);
        assertTrue(s.runUntil(3, () -> s.logic.gate() != DriverMapLogic.Gate.CLOSING));
        assertEquals(DriverMapLogic.Gate.CLOSED, s.logic.gate());
        double waited = s.in.t - t0;
        assertTrue("closed after " + waited + " s", waited >= s.logic.closeMaxWaitS - 1e-9);
        assertTrue("closed after " + waited + " s", waited <= s.logic.closeMaxWaitS + 0.1);
    }

    /**
     * round 36: the clearance is reported just before the 0.5 s reverse deadline (verify state, fresh readings
     * pending), a shortfall is reported just after it: the reverse resumes (the timer was paused), no BACK-OFF fault,
     * and the blocker opens once fresh readings confirm the clearance
     */
    @Test
    public void theReverseTimerPausesWhileVerifying() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(2);
        double[] t0 = {Double.NaN};
        boolean[] done = {false};
        s.extra = i -> {
            if (done[0] || s.logic.gate() != DriverMapLogic.Gate.BACK_OFF) {
                if (!Double.isNaN(t0[0])) {
                    done[0] = true;                          // BACK_OFF is over: real readings again
                }
                return;
            }
            if (Double.isNaN(t0[0])) {
                t0[0] = i.t;
            }
            double tb = i.t - t0[0] + 1e-9, ref = s.logic.backOffRefTicks();
            if (tb < 0.44) {
                i.idxTicks = ref - 10;                       // reversing, not there yet ...
                i.idxVel = tb >= 0.40 ? 60 : -300;           // ... with a forward blip (a settling stack) at the end
            } else if (tb < 0.54) {
                i.idxTicks = ref - 45;                       // the clearance reported just before the deadline; one
                i.idxVel = tb >= 0.48 && tb < 0.50 ? 60 : 0; // more blip: fresh readings stay pending (verify state)
            } else if (tb < 0.58) {
                i.idxTicks = ref - 30;                       // a shortfall just after the old 0.5 s deadline
                i.idxVel = -300;
            } else {
                i.idxTicks = ref - 45;                       // there again, and still
                i.idxVel = 0;
            }
        };
        s.tap("x");
        boolean open = s.runUntil(6, () -> s.logic.gate() == DriverMapLogic.Gate.OPEN
                || s.logic.gate() == DriverMapLogic.Gate.FAULT);
        assertTrue("reached OPEN " + s.gateLog, open && s.logic.gate() == DriverMapLogic.Gate.OPEN);
        assertTrue("no BACK-OFF fault " + s.gateLog, !String.join(",", s.gateLog).contains("FAULT"));
    }
}
