package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

/** review round 33: "still" needs fresh encoder readings after the last indexer command, not only elapsed time */
public class DriverMapRound33Test {
    /**
     * a saved back-off, the gate fails once, readiness returns, RB is pressed rbAfter later for one loop; optional 80 ms
     * loop at the stop-command update. Returns {reached OPEN, direct reuse after the RB command, qualifying (fresh,
     * stationary) readings counted after the stop-command update when OPENING began, min clearance during OPENING}
     */
    static double[] run(int lag, double tau, double rbAfter, boolean gap, double stillLagS) {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.idxLagLoops = lag;
        s.sim.idxAccelTauS = tau;
        s.logic.stillLagS = stillLagS;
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
        assertTrue(s.runUntil(6, () -> once[0]));
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        s.run(0.3);
        bad[0] = false;
        s.run(rbAfter);
        int logAt = s.gateLog.size();
        boolean[] cmd = {false}, gapDone = {false};
        int[] q = {0}, qAtOpening = {-1};
        double[] prevCmd = {0};
        double stall = s.cfg.idxStillTicksPerS;           // 11 Dec: the still test is 45 t/s
        // round 34: qualifying readings counted like the logic, from the stop-command update on: a reading after an
        // update without an indexer command, finite and not moving
        s.beforeSim = o -> {
            s.sim.dt = 0.02;
            double v = s.in.idxVel;
            if (prevCmd[0] != 0 || !Double.isFinite(v) || Math.abs(v) >= stall) {
                q[0] = 0;
            } else {
                q[0]++;
            }
            if (o.indexer != 0 && s.logic.gate() == DriverMapLogic.Gate.CLOSED) {
                cmd[0] = true;
            } else if (cmd[0] && prevCmd[0] != 0 && gap && !gapDone[0]) {
                gapDone[0] = true;
                s.sim.dt = 0.08;                             // the stop-command update's loop takes 80 ms
            }
            prevCmd[0] = o.indexer;
            if (cmd[0] && qAtOpening[0] < 0 && s.logic.gate() == DriverMapLogic.Gate.OPENING) {
                qAtOpening[0] = q[0];
            }
        };
        s.storePress();                                 // 7 Dec: a STORE press (with LB), RB held
        double[] minClear = {Double.POSITIVE_INFINITY};
        boolean open = s.runUntil(4, () -> {
            s.in.rb = false;
            if (s.logic.gate() == DriverMapLogic.Gate.OPENING) {
                minClear[0] = Math.min(minClear[0], s.logic.backOffRefTicks() - s.sim.idxTicks);
            }
            return s.logic.gate() == DriverMapLogic.Gate.OPEN;
        });
        String after = String.join(", ", s.gateLog.subList(logAt, s.gateLog.size()));
        boolean reused = cmd[0] && after.contains("OPENING")
                && (!after.contains("BACK_OFF") || after.indexOf("OPENING") < after.indexOf("BACK_OFF"));
        return new double[]{open ? 1 : 0, reused ? 1 : 0, qAtOpening[0], minClear[0]};
    }

    /**
     * #1: lag 3; one RB load loop, the stop-command update's loop takes 80 ms (pre-command readings still queued): no
     * reuse of the saved back-off before 3 qualifying readings; clearance >= 35 throughout OPENING
     */
    @Test
    public void aLongLoopIsNoSubstituteForFreshReadings() {
        int direct = 0;
        for (double tau : new double[]{0.05, 0.1}) {
            for (int k = 0; k <= 12; k++) {
                String at = "tau " + tau + " RB " + 0.02 * k;
                double[] r = run(3, tau, 0.02 * k, true, 0.08);
                assertTrue(at + ": reached OPEN", r[0] == 1);
                assertTrue(at + ": clearance " + r[3], r[3] >= LR1Config.INDEXER_BACKOFF_TICKS - 5 - 1e-9);
                if (r[1] == 1) {
                    direct++;
                    assertTrue(at + ": reused after " + r[2] + " qualifying readings", r[2] >= 3);
                }
            }
        }
        assertTrue("no case reused the saved back-off right after an RB command", direct > 0);
    }

    /**
     * round 34 #3: the count itself - with the time rule off (stillLagS 0), reuse is blocked after 2 qualifying
     * readings and allowed right after the 3rd
     */
    @Test
    public void reuseComesRightAfterTheThirdQualifyingReading() {
        int direct = 0, atThird = 0;
        for (int lag : new int[]{1, 2}) {
            for (int k = 0; k <= 12; k++) {
                String at = "lag " + lag + " RB " + 0.02 * k;
                double[] r = run(lag, 0.05, 0.02 * k, false, 0.0);
                assertTrue(at + ": reached OPEN", r[0] == 1);
                if (r[1] == 1) {
                    direct++;
                    assertTrue(at + ": reused after " + r[2] + " qualifying readings", r[2] >= 3);
                    if (r[2] == 3) {
                        atThird++;
                    }
                }
            }
        }
        assertTrue("no direct reuse at all", direct > 0);
        assertTrue("never reused right after the 3rd qualifying reading (" + direct + " reuses)", atThird > 0);
    }
}
