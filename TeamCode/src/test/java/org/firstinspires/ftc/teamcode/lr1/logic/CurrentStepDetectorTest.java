package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Random;

public class CurrentStepDetectorTest {

    /** synthetic indexer: 0.9 A running, a ball adds STEP A and slows the encoder 8 % for 0.4 s */
    private static int run(CurrentStepDetector d, double[] ballTimes, double step, double noise, double dt, long seed) {
        Random r = new Random(seed);
        int edges = 0;
        for (double t = 0; t < 12; t += dt) {
            double a = 0.9, v = 600;
            for (double b : ballTimes) {
                if (t >= b && t < b + 0.4) {
                    a += step;
                    v *= 0.92;
                }
            }
            if (d.update(t, a + noise * r.nextGaussian(), v)) {
                edges++;
            }
        }
        return edges;
    }

    @Test
    public void oneEdgePerBallAtTheRobotLoopRate() {
        CurrentStepDetector d = new CurrentStepDetector();
        int edges = run(d, new double[]{1, 3, 5, 7, 9}, 0.5, 0.0, 0.02, 1);
        assertEquals(5, edges);
        assertEquals(0.5, d.edgeSteps().mean(), 0.2);
    }

    @Test
    public void fastBenchLoopStillOneEdgePerBall() {
        CurrentStepDetector d = new CurrentStepDetector();
        assertEquals(5, run(d, new double[]{1, 3, 5, 7, 9}, 0.5, 0.0, 0.004, 2));
    }

    @Test
    public void decimationEmulatesTwentyMillisecondLoop() {
        CurrentStepDetector d = new CurrentStepDetector();
        d.samplePeriodS = 0.02;
        assertEquals(5, run(d, new double[]{1, 3, 5, 7, 9}, 0.5, 0.0, 0.004, 3));
    }

    @Test
    public void noFalseEdgesOnModelNoise() {
        CurrentStepDetector d = new CurrentStepDetector();
        assertEquals(0, run(d, new double[]{}, 0.5, 0.08, 0.02, 4));
    }

    @Test
    public void smallStepBelowThresholdIsMissed() {
        CurrentStepDetector d = new CurrentStepDetector();
        assertEquals(0, run(d, new double[]{2, 6}, 0.15, 0.0, 0.02, 5));
    }

    @Test
    public void currentStepWithoutEncoderDipNeedsTheSwitch() {
        CurrentStepDetector d = new CurrentStepDetector();
        int edges = 0;
        for (double t = 0; t < 4; t += 0.02) {
            double a = t >= 2 && t < 2.4 ? 1.5 : 0.9;
            if (d.update(t, a, 600)) {
                edges++;
            }
        }
        assertEquals(0, edges);
        d.reset();
        d.requireVelDip = false;
        edges = 0;
        for (double t = 0; t < 4; t += 0.02) {
            double a = t >= 2 && t < 2.4 ? 1.5 : 0.9;
            if (d.update(t, a, 600)) {
                edges++;
            }
        }
        assertEquals(1, edges);
    }

    @Test
    public void modelNoiseDetectsMostBalls() {
        CurrentStepDetector d = new CurrentStepDetector();
        double[] balls = new double[50];
        for (int i = 0; i < 50; i++) {
            balls[i] = 0.5 + i * 0.22;
        }
        int edges = 0;
        Random r = new Random(7);
        for (double t = 0; t < 12; t += 0.02) {
            double a = 0.9, v = 600;
            for (double b : balls) {
                if (t >= b && t < b + 0.15) {
                    a += 0.5;
                    v *= 0.92;
                }
            }
            if (d.update(t, a + 0.08 * r.nextGaussian(), v)) {
                edges++;
            }
        }
        assertTrue("edges " + edges, edges >= 45 && edges <= 52);
    }
}
