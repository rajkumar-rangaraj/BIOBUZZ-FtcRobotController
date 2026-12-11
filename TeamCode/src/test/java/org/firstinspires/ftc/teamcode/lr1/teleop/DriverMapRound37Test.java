package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.function.DoubleUnaryOperator;

/**
 * review round 37: the BACK_OFF reverse-motion timer counts REAL elapsed time with reverse power on (paused only in the
 * verify state, never reset by it); the 1.2 s overall cap is never paused
 */
public class DriverMapRound37Test {
    /** the reported encoder during BACK_OFF, by the time since its first update: {ticks below the reference, speed} */
    interface Script {
        double[] at(double tb);
    }

    /** returns {seconds from the first BACK_OFF update to the FAULT (NaN = none), 1 if it reached OPEN} */
    private static double[] backOff(Script script, DoubleUnaryOperator loopDt) {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(2);
        double[] t0 = {Double.NaN};
        s.extra = i -> {
            if (s.logic.gate() != DriverMapLogic.Gate.BACK_OFF) {
                return;
            }
            if (Double.isNaN(t0[0])) {
                t0[0] = i.t;
            }
            double[] r = script.at(i.t - t0[0] + 1e-9);
            i.idxTicks = s.logic.backOffRefTicks() - r[0];
            i.idxVel = r[1];
        };
        s.beforeSim = o -> s.sim.dt = s.logic.gate() == DriverMapLogic.Gate.BACK_OFF && !Double.isNaN(t0[0])
                ? loopDt.applyAsDouble(s.sim.t - t0[0]) : 0.02;
        s.tap("x");
        s.runUntil(8, () -> s.logic.gate() == DriverMapLogic.Gate.FAULT || s.logic.gate() == DriverMapLogic.Gate.OPEN);
        double fault = s.logic.gate() == DriverMapLogic.Gate.FAULT ? s.in.t - t0[0] : Double.NaN;
        return new double[]{fault, s.logic.gate() == DriverMapLogic.Gate.OPEN ? 1 : 0};
    }

    /** #1: reverse motion that never reaches the clearance: FAULT at ~0.5 s of reverse, not at the 1.2 s cap */
    @Test
    public void theReverseDeadlineUsesRealTime() {
        for (double loop : new double[]{0.02, 0.10, 0.25}) {
            double[] r = backOff(tb -> new double[]{10, -300}, x -> loop);
            assertTrue("loop " + loop + ": a FAULT", !Double.isNaN(r[0]));
            assertTrue("loop " + loop + ": FAULT after " + r[0] + " s", r[0] <= 0.5 + loop + 1e-6);
        }
    }

    /** #1: one long interval crosses the deadline and its update reports the clearance: FAULT, the blocker stays shut */
    @Test
    public void aLongIntervalAcrossTheDeadlineFaults() {
        double[] r = backOff(tb -> tb < 0.32 ? new double[]{10, -300} : new double[]{45, 0},   // clear: after it
                x -> x >= 0.29 && x < 0.31 ? 0.3 : 0.02);   // one 300 ms loop at ~0.3 s
        assertTrue("FAULT (not OPEN) after the long interval", !Double.isNaN(r[0]));
        assertEquals(0, r[1], 0);
    }

    /** #2: verify, then the clearance stays short: the reverse time carries on - FAULT before the 1.2 s cap */
    @Test
    public void thePausedReverseTimeIsCarriedForward() {
        double[] r = backOff(tb -> {
            if (tb < 0.44) {
                return new double[]{10, tb >= 0.40 ? 60 : -300};   // 11 Dec: a blip must beat the 45 t/s still test
            } else if (tb < 0.54) {
                return new double[]{45, tb >= 0.48 && tb < 0.50 ? 60 : 0};   // verify state (fresh readings pending)
            }
            return new double[]{30, -300};                                     // short from here on
        }, x -> 0.02);
        assertTrue("a FAULT", !Double.isNaN(r[0]));
        // 0.44 s reversing + 0.10 s verifying (paused) + the rest of the 0.5 s reverse budget
        assertTrue("FAULT after " + r[0] + " s", r[0] <= 0.5 + 0.10 + 0.04 + 1e-6);
    }

    /** #2: staying in the verify state (the stack keeps settling) does not pause the 1.2 s overall cap */
    @Test
    public void theCapIsNeverPaused() {
        double[] r = backOff(tb -> tb < 0.2 ? new double[]{10, -300}
                : new double[]{45, ((int) Math.round(tb / 0.02)) % 2 == 0 ? 60 : 0}, x -> 0.02);
        assertTrue("a FAULT at the cap", !Double.isNaN(r[0]));
        assertTrue("FAULT after " + r[0] + " s", r[0] >= 1.2 - 0.04 && r[0] <= 1.2 + 0.06);
    }
}
