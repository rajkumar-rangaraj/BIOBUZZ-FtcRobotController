package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;

import org.junit.Test;

/** review 3: retarget, loop-cadence independence, encoder-count jitter, real ball shapes */
public class DipDetectorTest {
    private static final double TARGET = 2600, COUNT = 60.0 * 20 / 28;   // one count of a 50 ms window

    /** SOFTWARE_PLAN / BALL_TIMELINE shape: the speed falls by depth in 40 ms, recovers linearly in 0.2 s */
    private static double ball(double t, double contact, double depth) {
        double dt = t - contact;
        if (dt < 0) {
            return 0;
        }
        if (dt < 0.04) {
            return depth * dt / 0.04;
        }
        return Math.max(0, depth * (1 - (dt - 0.04) / 0.20));
    }

    /** dips counted on a 3 s trace with two balls (contacts at 1.0 s and 1.6 s), sampled every cadence from phase */
    private static int dips(double cadence, double phase, double depth, double jitter) {
        DipDetector d = new DipDetector();
        int n = 0, i = 0;
        for (double t = phase; t < 3.0; t += cadence, i++) {
            double drop = Math.max(ball(t, 1.0, depth), ball(t, 1.6, depth));
            double j = jitter == 0 ? 0 : (i % 2 == 0 ? jitter : -jitter);
            if (d.update(t, TARGET * (1 - drop) + j, true, TARGET)) {
                n++;
            }
        }
        return n;
    }

    @Test
    public void realBallDipsCountOnceEachAtEveryCadenceAndPhase() {
        double[][] cases = {{0.010, 0.05}, {0.010, 0.066}, {0.020, 0.05}, {0.020, 0.066}, {0.035, 0.05},
                {0.035, 0.066}, {0.050, 0.06}, {0.050, 0.066}};
        for (double[] c : cases) {
            for (int p = 0; p < 7; p++) {
                double phase = c[0] * p / 7.0;
                assertEquals("cadence " + c[0] + " depth " + c[1] + " phase " + phase, 2, dips(c[0], phase, c[1], 0));
            }
        }
    }

    @Test
    public void aBallWithOneCountOfJitterStillCounts() {
        for (int p = 0; p < 5; p++) {
            assertEquals(2, dips(0.020, 0.004 * p, 0.066, COUNT));
        }
    }

    @Test
    public void encoderCountJitterIsNeverABall() {
        // every +-1-count pattern, incl. a long +43 stretch followed by -43 readings
        int[][] patterns = {{1, -1}, {1, 1, 1, 1, 1, -1, -1}, {1, 1, 1, 1, 1, 1, 1, -1, -1, -1}, {0, 1, 0, -1},
                {1, 1, -1, -1}};
        for (double cadence : new double[]{0.010, 0.020, 0.035, 0.050}) {
            for (int[] pat : patterns) {
                DipDetector d = new DipDetector();
                int i = 0;
                for (double t = 0; t < 3; t += cadence, i++) {
                    assertFalse(d.update(t, TARGET + pat[i % pat.length] * COUNT, true, TARGET));
                }
            }
        }
    }

    @Test
    public void anyRetargetAboveHalfAPercentClearsTheBaseline() {
        DipDetector d = new DipDetector();
        double t = 0;
        for (int i = 0; i < 10; i++, t += 0.02) {
            d.update(t, 2680, true, 2680);
        }
        // 2680 -> 2600 is inside the old ready band, but a retarget: 2599 / 2560 against the 2680 readings is no ball
        assertFalse(d.update(t, 2599, true, 2600));
        t += 0.02;
        assertFalse(d.update(t, 2560, true, 2600));
        t += 0.02;
        assertFalse(d.update(t, 2560, true, 2600));
    }

    @Test
    public void aSingleBadSampleIsNoBall() {
        DipDetector d = new DipDetector();
        double t = 0;
        for (int i = 0; i < 10; i++, t += 0.02) {
            d.update(t, TARGET, true, TARGET);
        }
        assertFalse(d.update(t, 2400, true, TARGET));       // one glitch ...
        t += 0.02;
        assertFalse(d.update(t, TARGET, true, TARGET));     // ... and back: not a ball
    }

    @Test
    public void noBaselineNoDipAndNaNNeverCounts() {
        DipDetector d = new DipDetector();
        assertFalse(d.update(0.00, TARGET, true, TARGET));
        assertFalse(d.update(0.02, 2300, true, TARGET));    // no reading across the 0.1 s boundary yet
        assertFalse(d.update(0.04, 2300, true, TARGET));
        DipDetector n = new DipDetector();
        double t = 0;
        for (int i = 0; i < 10; i++, t += 0.02) {
            n.update(t, TARGET, true, TARGET);
        }
        assertFalse(n.update(t, Double.NaN, true, TARGET));
        assertFalse(n.update(t + 0.02, Double.NaN, true, TARGET));
    }

    @Test
    public void noKickNoBall() {
        DipDetector d = new DipDetector();
        double t = 0;
        for (int i = 0; i < 30; i++, t += 0.02) {
            d.update(t, TARGET, false, TARGET);
        }
        assertFalse(d.update(t, 2400, false, TARGET));
        assertFalse(d.update(t + 0.02, 2400, false, TARGET));
    }
}
