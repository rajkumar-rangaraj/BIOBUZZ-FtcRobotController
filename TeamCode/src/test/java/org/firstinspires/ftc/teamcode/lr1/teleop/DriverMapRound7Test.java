package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** review round 7: one test per bug (each failed before its fix) */
public class DriverMapRound7Test {
    /**
     * #1: RB tapped on a slow indexer (4-loop-old reading, 0.5 s spin-up): no false FEED STUCK, every ball fires.
     * 7 Dec: ONE tap (SHOOT ALL) now shoots the whole stack - repeated taps would stop / restart the volley
     */
    @Test
    public void rbTapsOnASlowIndexerShootEverything() {
        double[][] taps = {{0.04, 0.30}, {0.30, 0.30}};
        for (double[] tap : taps) {
            DriverMapHarness s = new DriverMapHarness();
            s.sim.idxLagLoops = 4;
            s.sim.idxAccelTauS = 0.5;
            s.preload(3);
            s.tap("x");
            String at = "tap " + tap[0];
            s.in.rb = true;
            s.run(tap[0]);
            s.in.rb = false;
            s.runUntil(10, () -> s.sim.fired >= 3 || !s.logic.gateFault().isEmpty());
            assertEquals(at + " " + s.gateLog, "", s.logic.gateFault());
            assertEquals(at + " " + s.gateLog, 3, s.sim.fired);
            assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
        }
    }

    /** #2: a back-off cancelled (B) on the loop where a late sample crosses the deadline: CLOSED, not FAULT */
    @Test
    public void aCancelledBackOffIsNotAFaultEvenAtTheDeadline() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(2);
        double[] ref = {Double.NaN};
        int[] n = {0};
        s.extra = i -> {
            if (s.logic.gate() != DriverMapLogic.Gate.BACK_OFF) {
                return;
            }
            n[0]++;
            if (Double.isNaN(ref[0])) {
                ref[0] = i.idxTicks;
            }
            i.idxVel = -300;                                 // reverse motion seen at once
            if (n[0] == 25) {                                // 0.48 s + a 40 ms loop = 0.52 s, 42 ticks, B pressed
                s.sim.t += 0.04;
                i.t = s.sim.t;
                i.idxTicks = ref[0] - 42;
                i.b = true;
            } else {
                i.idxTicks = ref[0];
            }
        };
        s.tap("x");
        assertTrue(s.runUntil(3, () -> n[0] >= 25));
        s.extra = i -> { };
        s.in.b = false;
        s.step();
        assertEquals(s.gateLog.toString(), "", s.logic.gateFault());
        assertEquals(DriverMapLogic.Gate.CLOSED, s.logic.gate());
    }
}
