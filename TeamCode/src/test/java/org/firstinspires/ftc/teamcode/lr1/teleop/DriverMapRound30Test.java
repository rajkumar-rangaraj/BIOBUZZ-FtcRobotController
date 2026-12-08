package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

/**
 * review round 30: a saved back-off counts only while the stack still has its clearance (RB may have pushed it
 * forward); the last powered gentle-pull reading after RB release is credited exactly once
 */
public class DriverMapRound30Test {
    /** #1: back-off done, the gate fails, a short RB press brings the stack forward: BACK_OFF again before OPENING */
    @Test
    public void rbAfterTheBackOffNeedsAFreshBackOff() {
        DriverMapHarness s = new DriverMapHarness();
        s.cfg.leadEnabled = false;
        s.cfg.releaseLeadS = 0;
        s.preload(2);
        boolean[] bad = {false}, once = {false};
        s.extra = i -> {
            double ref = s.logic.backOffRefTicks();
            if (!once[0] && s.logic.gate() == DriverMapLogic.Gate.BACK_OFF && ref - i.idxTicks >= 30) {
                bad[0] = true;                               // the readiness recheck will fail (once)
                once[0] = true;
            }
            if (bad[0]) {
                i.vy = 40;                                   // too fast: no opening
            }
        };
        s.tap("x");
        assertTrue(s.runUntil(6, () -> bad[0]));
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        s.run(0.3);
        double ref = s.logic.backOffRefTicks();
        assertTrue("backed off: " + (ref - s.sim.idxTicks), ref - s.sim.idxTicks >= LR1Config.INDEXER_BACKOFF_TICKS - 5);
        s.in.rb = true;                                      // a short RB: the stack goes most of the way forward
        assertTrue(s.runUntil(2, () -> s.sim.idxTicks >= ref - 40));
        s.in.rb = false;
        s.run(0.3);
        assertTrue("forward again: " + (ref - s.sim.idxTicks), ref - s.sim.idxTicks < LR1Config.INDEXER_BACKOFF_TICKS - 5);
        assertTrue("not all the way back: " + (ref - s.sim.idxTicks), ref - s.sim.idxTicks > 5);
        int logAt = s.gateLog.size();
        bad[0] = false;                                      // the gates pass again
        double[] atRetract = {Double.NaN};
        boolean[] retracted = {false};
        assertTrue(s.gateLog.toString(), s.runUntil(6, () -> {
            if (s.out.blockerRetract && !retracted[0]) {
                retracted[0] = true;
                atRetract[0] = ref - s.sim.idxTicks;
            }
            return retracted[0];
        }));
        String after = String.join(", ", s.gateLog.subList(logAt, s.gateLog.size()));
        assertTrue("BACK_OFF before OPENING: " + after, after.indexOf("BACK_OFF") >= 0
                && after.indexOf("BACK_OFF") < after.indexOf("OPENING"));
        assertTrue("clearance at the retract " + atRetract[0], atRetract[0] >= LR1Config.INDEXER_BACKOFF_TICKS - 5);
    }

    /** #2: the feed paused mid-pull (7 Dec: LB during SHOOT ALL): the last powered reading is credited exactly once */
    @Test
    public void theLastPoweredReadingIsCreditedOnce() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        assertTrue(s.aimAndOpen(6));
        s.in.rb = true;
        assertTrue(s.runUntil(3, () -> s.logic.rollerDwellS() >= 0.1));
        s.in.rb = false;
        s.in.lb = true;
        s.step();                                            // the release loop: rollers off
        double atRelease = s.logic.rollerDwellS();
        s.run(0.5);
        assertEquals("one reading's interval after the release", atRelease + 0.02, s.logic.rollerDwellS(), 1e-6);
    }
}
