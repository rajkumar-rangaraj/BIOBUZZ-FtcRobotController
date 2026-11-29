package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Random;

/** a simple flywheel plant (6000 RPM motor, 1:1, 28 ticks/rev) driven by FlywheelController, shots as speed drops */
public class FlywheelControllerTest {

    private static final double FREE = 2800;     // ticks/s at 12 V, power 1
    private static final double TAU = 0.45;      // s, wheel + motor time constant

    @Test
    public void reachesTargetWithLittleOvershootAndHolds() {
        FlywheelController c = new FlywheelController();
        ReadyGate ready = new ReadyGate();
        double target = 3000 * 28 / 60.0, w = 0, peak = 0, tReady = Double.NaN;
        for (double t = 0; t < 4; t += 0.01) {
            double p = c.update(0.01, target, w, 12.0);
            w += (p * FREE * 0.97 - w) / TAU * 0.01;        // 3 % friction the feedforward does not know
            peak = Math.max(peak, w);
            if (ready.update(t, w, target) && Double.isNaN(tReady)) {
                tReady = t;
            }
        }
        assertEquals(target, w, 0.005 * target);
        assertTrue("overshoot " + peak / target, peak < 1.02 * target);
        assertTrue("ready at " + tReady, tReady < 3.0);
    }

    @Test
    public void batteryCompensationRaisesPowerAtLowVolts() {
        FlywheelController c = new FlywheelController();
        double hi = c.update(0.01, 1400, 1400, 12.5);
        c.reset();
        double lo = c.update(0.01, 1400, 1400, 11.5);
        assertTrue(lo > hi);
    }

    @Test
    public void analyzerFindsEveryShotAndItsDip() {
        FlywheelController c = new FlywheelController();
        ShotAnalyzer a = new ShotAnalyzer();
        Random r = new Random(3);
        double target = 2700 * 28 / 60.0, w = 0, ticks = 0;
        int shotsFired = 0;
        double nextShot = 3.0;
        for (double t = 0; t < 20; t += 0.005) {
            double p = c.update(0.005, target, w, 12.0);
            w += (p * FREE - w) / TAU * 0.005;
            if (t >= nextShot) {
                w *= 1 - (0.057 + 0.003 * r.nextGaussian());  // a ball takes ~5.7 % (SHOT_SIM)
                shotsFired++;
                nextShot += 0.8;
            }
            ticks += w * 0.005;
            a.update(t, Math.floor(ticks), w, target);
        }
        assertEquals(shotsFired, a.shots().size());
        assertEquals(5.7, a.dipStats().mean(), 0.6);
        assertTrue(a.recoveryStats().mean() < 0.6);
        assertTrue(a.preSpeedStats().cvPercent() < 1.0);
        assertTrue(a.exitSpeedProxySigmaPct() > 0);
    }
}
