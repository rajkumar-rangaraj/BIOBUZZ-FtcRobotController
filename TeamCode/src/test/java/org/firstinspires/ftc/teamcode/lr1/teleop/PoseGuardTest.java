package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class PoseGuardTest {
    @Test
    public void oneGlitchIsRejectedAndTheLastPoseKept() {
        PoseGuard g = new PoseGuard();
        assertTrue(g.accept(0.00, 10, 10, 0));
        assertTrue(g.accept(0.02, 10.5, 10, 0));
        assertFalse(g.accept(0.04, 60, 10, 0));             // 50 in in 20 ms
        assertEquals(10.5, g.x(), 1e-12);
        assertFalse(g.latched());
        assertTrue(g.accept(0.06, 11.0, 10, 0));
        assertFalse(g.accept(0.08, Double.NaN, 10, 0));
        assertEquals(2, g.glitches());
    }

    @Test
    public void aRealJumpLatchesUntilReset() {
        PoseGuard g = new PoseGuard();
        g.accept(0, 10, 10, 0);
        for (int i = 1; i <= 3; i++) {
            g.accept(i * 0.02, 80, 80, 0);
        }
        assertTrue(g.latched());
        g.reset(0.1, 59.3, 10.5, -Math.PI / 2);
        assertFalse(g.latched());
        assertTrue(g.accept(0.12, 59.4, 10.5, -Math.PI / 2));
    }

    @Test
    public void headingWrapIsNotATurn() {
        PoseGuard g = new PoseGuard();
        g.accept(0, 0, 0, Math.PI - 0.01);
        assertTrue(g.accept(0.02, 0, 0, -Math.PI + 0.01));
    }

    @Test
    public void rateEstimatorFiltersAndSurvivesNan() {
        RateEstimator r = new RateEstimator(0, false);
        r.update(0, 0);
        assertEquals(10.0, r.update(0.1, 1.0), 1e-9);
        assertEquals(0.0, r.update(0.2, Double.NaN), 0);
        assertEquals(0.0, r.update(0.3, 5), 0);              // restart after NaN: no spike
        RateEstimator a = new RateEstimator(0, true);
        a.update(0, Math.PI - 0.05);
        assertEquals(1.0, a.update(0.1, -Math.PI + 0.05), 1e-9);   // across the wrap: +0.1 rad in 0.1 s
    }
}
