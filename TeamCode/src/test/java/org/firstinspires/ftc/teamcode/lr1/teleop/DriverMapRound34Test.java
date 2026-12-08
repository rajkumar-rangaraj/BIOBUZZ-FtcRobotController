package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

/**
 * review round 34: the fallback BACK_OFF completion and CLOSING's BLOCK both need FRESH stationary indexer readings
 * (a long loop with a queued zero-speed reading is no evidence)
 */
public class DriverMapRound34Test {
    /**
     * #1: a saved back-off, an RB pulse, then a 0.5 s loop expires the pre-back-off wait while the readings still
     * predate the pulse (lag 3): the fallback BACK_OFF must not complete before 3 fresh readings
     */
    @Test
    public void theFallbackBackOffNeedsFreshReadings() {
        int fallbacks = 0;
        for (double tau : new double[]{0.05, 0.1}) {
            for (int k = 0; k <= 30; k++) {
                String at = "tau " + tau + " RB " + 0.02 * k;
                DriverMapHarness s = new DriverMapHarness();
                s.sim.idxLagLoops = 3;
                s.sim.idxAccelTauS = tau;
                s.cfg.leadEnabled = false;
                s.cfg.releaseLeadS = 0;
                s.logic.preBackOffMaxS = 0;                  // the stillness wait expires at once: the fallback runs
                s.preload(2);
                boolean[] bad = {false}, once = {false}, cmd = {false}, longDone = {false};
                int[] after = {-1}, atOpening = {-1};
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
                        i.idxTicks = stale[0];                // the hub has not refreshed: readings from before
                        i.idxVel = 0;                        // the RB pulse (the long loop and the one after)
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
                    s.sim.dt = 0.02;
                    if (o.indexer > 0 && s.logic.gate() == DriverMapLogic.Gate.CLOSED) {
                        cmd[0] = true;
                        after[0] = -1;
                        stale[0] = s.in.idxTicks;
                    } else if (cmd[0]) {
                        after[0]++;                          // 0 = the stop-command update
                        if (after[0] == 1 && !longDone[0]) {
                            longDone[0] = true;
                            s.sim.dt = 0.5;                  // a 0.5 s loop: the pre-back-off wait expires
                        }
                    }
                };
                s.storePress();                                 // 7 Dec: a STORE press (with LB), RB held
                double[] minClear = {Double.POSITIVE_INFINITY};
                boolean open = s.runUntil(5, () -> {
                    s.in.rb = false;
                    if (s.logic.gate() == DriverMapLogic.Gate.OPENING) {
                        if (atOpening[0] < 0) {
                            atOpening[0] = after[0];
                        }
                        minClear[0] = Math.min(minClear[0], s.logic.backOffRefTicks() - s.sim.idxTicks);
                    }
                    return s.logic.gate() == DriverMapLogic.Gate.OPEN;
                });
                assertTrue(at + ": reached OPEN " + s.gateLog, open);
                assertTrue(at + ": clearance " + minClear[0], minClear[0] >= LR1Config.INDEXER_BACKOFF_TICKS - 5 - 1e-9);
                String afterRb = String.join(", ", s.gateLog.subList(logAt, s.gateLog.size()));
                if (cmd[0] && atOpening[0] >= 0 && afterRb.contains("BACK_OFF")) {
                    fallbacks++;
                    assertTrue(at + ": OPENING " + atOpening[0] + " updates after the stop command " + s.gateLog,
                            atOpening[0] >= 3);
                }
            }
        }
        assertTrue("no fallback BACK_OFF case ran", fallbacks > 0);
    }

    /** #2: a short feed pulse interrupted by B, then a 0.35 s loop with queued zero-speed readings: no BLOCK yet */
    @Test
    public void closingWaitsForFreshStationaryReadings() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.idxLagLoops = 3;
        s.sim.balls.clear();
        assertTrue(s.aimAndOpen(6));
        s.run(0.5);
        s.in.rb = true;
        s.step();                                            // a one-loop feed pulse: its motion not yet in the readings
        s.in.rb = false;
        boolean[] longDone = {false};
        s.beforeSim = o -> {
            s.sim.dt = 0.02;
            if (!longDone[0] && s.logic.gate() == DriverMapLogic.Gate.CLOSING) {
                longDone[0] = true;
                s.sim.dt = 0.35;                             // the next update comes 350 ms later
            }
        };
        s.set("b", true);
        assertTrue(s.runUntil(1, () -> longDone[0]));
        s.set("b", false);
        s.step();                                            // the update after the long loop
        assertTrue("still retracted right after the long loop: " + s.gateLog, s.out.blockerRetract);
        assertEquals(DriverMapLogic.Gate.CLOSING, s.logic.gate());
        assertTrue("then it closes " + s.gateLog, s.runUntil(2, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
    }
}
