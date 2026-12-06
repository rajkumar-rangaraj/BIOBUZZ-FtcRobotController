package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

/** review round 33: "still" needs fresh encoder readings after the last indexer command, not only elapsed time */
public class DriverMapRound33Test {
    /**
     * #1: lag 3; one RB load loop, then the loop right after the command stops takes 80 ms (pre-command readings still
     * queued): the saved back-off is not reused before 3 fresh readings; clearance >= 35 throughout OPENING
     */
    @Test
    public void aLongLoopIsNoSubstituteForFreshReadings() {
        int direct = 0;
        for (double tau : new double[]{0.05, 0.1}) {
            for (int k = 0; k <= 12; k++) {
                String at = "tau " + tau + " RB " + 0.02 * k;
                DriverMapHarness s = new DriverMapHarness();
                s.sim.idxLagLoops = 3;
                s.sim.idxAccelTauS = tau;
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
                bad[0] = false;
                s.run(0.02 * k);
                int logAt = s.gateLog.size();
                boolean[] cmd = {false}, gapDone = {false};
                int[] loopsSinceCmd = {-1}, loopsAtOpening = {-1};
                s.beforeSim = o -> {
                    s.sim.dt = 0.02;
                    if (o.indexer != 0 && s.logic.gate() == DriverMapLogic.Gate.CLOSED) {
                        cmd[0] = true;
                        loopsSinceCmd[0] = 0;
                    } else if (cmd[0] && loopsSinceCmd[0] >= 0) {
                        loopsSinceCmd[0]++;
                        if (!gapDone[0]) {
                            gapDone[0] = true;
                            s.sim.dt = 0.08;                 // the loop right after the command stopped: 80 ms
                        }
                    }
                };
                s.in.rb = true;
                double[] minClear = {Double.POSITIVE_INFINITY};
                boolean open = s.runUntil(4, () -> {
                    s.in.rb = false;
                    if (s.logic.gate() == DriverMapLogic.Gate.OPENING) {
                        if (loopsAtOpening[0] < 0) {
                            loopsAtOpening[0] = loopsSinceCmd[0];
                        }
                        minClear[0] = Math.min(minClear[0], s.logic.backOffRefTicks() - s.sim.idxTicks);
                    }
                    return s.logic.gate() == DriverMapLogic.Gate.OPEN;
                });
                assertTrue(at + ": reached OPEN " + s.gateLog, open);
                assertTrue(at + ": clearance " + minClear[0], minClear[0] >= LR1Config.INDEXER_BACKOFF_TICKS - 5 - 1e-9);
                String after = String.join(", ", s.gateLog.subList(logAt, s.gateLog.size()));
                boolean reused = cmd[0] && after.contains("OPENING")
                        && (!after.contains("BACK_OFF") || after.indexOf("OPENING") < after.indexOf("BACK_OFF"));
                if (reused) {
                    direct++;
                    assertTrue(at + ": reused " + loopsAtOpening[0] + " loops after the command",
                            loopsAtOpening[0] >= 3);
                }
            }
        }
        assertTrue("no case reused the saved back-off right after an RB command", direct > 0);
    }
}
