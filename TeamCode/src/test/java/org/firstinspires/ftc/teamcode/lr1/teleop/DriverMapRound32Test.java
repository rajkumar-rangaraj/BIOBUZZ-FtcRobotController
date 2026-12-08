package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

/**
 * review round 32: "still" outlasts the encoder lag (saved back-off reuse, back-off completion after a stillness
 * timeout); START on the STACK EMPTY loop does not count as an RB release
 */
public class DriverMapRound32Test {
    /**
     * a saved back-off, the gate fails once, then readiness returns and RB is pressed rbAfter later (released after one
     * loop); returns {min clearance during OPENING, time from the last indexer command to OPENING, reached OPEN (1/0),
     * direct saved-back-off reuse after the RB command (1/0)}
     */
    static double[] reuse(int lag, double tau, double rbAfter) {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.idxLagLoops = lag;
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
        assertTrue(s.runUntil(6, () -> once[0]));
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        s.run(0.3);
        bad[0] = false;
        s.run(rbAfter);
        int logAt = s.gateLog.size();
        s.storePress();                                 // 7 Dec: a STORE press (with LB), RB held
        double[] minClear = {Double.POSITIVE_INFINITY}, lastCmdT = {Double.NaN}, openingT = {Double.NaN};
        boolean open = s.runUntil(4, () -> {
            if (s.out.indexer != 0 && s.logic.gate() == DriverMapLogic.Gate.CLOSED) {
                lastCmdT[0] = s.in.t;
            }
            s.in.rb = false;                                 // ... then released
            DriverMapLogic.Gate g = s.logic.gate();
            if (g == DriverMapLogic.Gate.OPENING) {          // (once OPEN the feed may move the stack: intended)
                if (Double.isNaN(openingT[0])) {
                    openingT[0] = s.in.t;
                }
                minClear[0] = Math.min(minClear[0], s.logic.backOffRefTicks() - s.sim.idxTicks);
            }
            return g == DriverMapLogic.Gate.OPEN;
        });
        String after = String.join(", ", s.gateLog.subList(logAt, s.gateLog.size()));
        boolean direct = !Double.isNaN(lastCmdT[0]) && after.contains("OPENING")
                && (!after.contains("BACK_OFF") || after.indexOf("OPENING") < after.indexOf("BACK_OFF"));
        return new double[]{minClear[0], openingT[0] - lastCmdT[0], open ? 1 : 0, direct ? 1 : 0};
    }

    /**
     * #1 (Opus 582 / 658): an RB load loop just before readiness turns steady, one hold loop, then reuse: a lagged
     * reading still says "still" - the reuse must wait stillLagS after the last indexer command, clearance >= 35
     */
    @Test
    public void aLaggedStillReadingDoesNotReuseTheBackOff() {
        int timed = 0;
        for (double tau : new double[]{0.05, 0.1}) {
            for (int lag : new int[]{1, 2, 3}) {
                for (int k = 0; k <= 12; k++) {
                    double[] r = reuse(lag, tau, 0.02 * k);
                    String at = "tau " + tau + " lag " + lag + " RB " + 0.02 * k;
                    assertEquals(at + ": reached OPEN", 1, r[2], 0);   // round 33: every case opens
                    assertTrue(at + ": clearance " + r[0], r[0] >= LR1Config.INDEXER_BACKOFF_TICKS - 5 - 1e-9);
                    if (r[3] == 1) {                                     // an RB command, then direct reuse
                        timed++;
                        assertTrue(at + ": OPENING " + r[1] + " s after the last indexer command", r[1] >= 0.08 - 1e-9);
                    }
                }
            }
        }
        assertTrue("no case reused the saved back-off right after an RB command (the timing never ran)", timed > 0);
    }

    /** #1 (GPT): forward motion held through the stillness timeout, with >= 40 ticks clearance: no retract meanwhile */
    @Test
    public void anAdvancingStackKeepsTheBlockerClosed() {
        DriverMapHarness s = new DriverMapHarness();
        s.cfg.leadEnabled = false;
        s.cfg.releaseLeadS = 0;
        s.preload(2);
        boolean[] bad = {false}, once = {false}, advancing = {false};
        s.extra = i -> {
            if (!once[0] && s.logic.gate() == DriverMapLogic.Gate.BACK_OFF
                    && s.logic.backOffRefTicks() - i.idxTicks >= 30) {
                bad[0] = true;
                once[0] = true;
            }
            if (bad[0]) {
                i.vy = 40;
            }
            if (advancing[0]) {
                i.idxVel = 200;                              // still moving forward (e.g. a late, slow stack)
            }
        };
        s.tap("x");
        assertTrue(s.runUntil(6, () -> once[0]));
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        s.run(0.3);
        advancing[0] = true;
        bad[0] = false;
        boolean[] retracted = {false};
        for (int k = 0; k < 50; k++) {                       // 1 s: through the 0.4 s stillness timeout
            s.step();
            retracted[0] |= s.out.blockerRetract;
        }
        assertFalse("the blocker retracted while the stack advanced " + s.gateLog, retracted[0]);
    }

    /** #2: START pressed on exactly the STACK EMPTY loop while RB is held: no storage feed until a fresh RB press */
    @Test
    public void startOnTheStackEmptyLoopIsNoRbRelease() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        s.preload(1);
        assertTrue(s.aimAndOpen(6));
        boolean[] started = {false};
        int[] startLoops = {0};
        s.extra = i -> {
            double max = s.logic.emptyMaxTicks();
            if (!started[0] && Double.isFinite(max) && i.idxTicks > max
                    && s.logic.emptyCreditTicks() + (i.idxTicks - max) >= s.logic.emptyTravelTicks()) {
                started[0] = true;
            }
            // START from the crossing loop, ~0.2 s, then released (the inputs object persists)
            i.start = started[0] && startLoops[0]++ < 10;
        };
        s.in.rb = true;
        assertTrue(s.runUntil(8, () -> startLoops[0] >= 10));
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        boolean fed = false;
        for (int k = 0; k < 50; k++) {                       // RB still held
            s.step();
            fed |= s.out.indexer > 0;
        }
        assertFalse("storage feed without a fresh RB press", fed);
        s.in.rb = false;
        s.tap("b");
        s.run(0.1);
        s.in.rb = true;                                      // a fresh press: storage feed (once in the load range)
        assertTrue("a fresh press feeds", s.runUntil(3, () -> s.out.indexer > 0));
    }
}
