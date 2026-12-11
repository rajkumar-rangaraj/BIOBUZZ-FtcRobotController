package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Random;

public class SmallLogicTest {
    @Test
    public void tunableParamsSelectChangeAndClip() {
        TunableParams p = new TunableParams()
                .add("thr", 0.25, 0.05, 0.05, 1.0, "%.2f")
                .addSwitch("enc", true);
        p.inc();
        assertEquals(0.30, p.get("thr"), 1e-9);
        for (int i = 0; i < 30; i++) {
            p.inc();
        }
        assertEquals(1.0, p.get("thr"), 1e-9);
        p.next();
        assertEquals("enc", p.selectedName());
        p.dec();
        assertTrue(!p.on("enc"));
        p.next();
        assertEquals("thr", p.selectedName());
        assertTrue(p.lines().get(0).startsWith(">>"));
    }

    @Test
    public void runningStats() {
        RunningStats s = new RunningStats();
        for (double x : new double[]{2, 4, 4, 4, 5, 5, 7, 9}) {
            s.add(x);
        }
        assertEquals(5.0, s.mean(), 1e-9);
        assertEquals(2.138, s.sd(), 1e-3);
        assertEquals(2.0, s.min(), 0);
        assertEquals(9.0, s.max(), 0);
    }

    @Test
    public void noiseMeterMeasuresQuietNoise() {
        NoiseMeter n = new NoiseMeter();
        Random r = new Random(1);
        for (double t = 0; t < 20; t += 0.01) {
            n.update(t, 0.9 + 0.08 * r.nextGaussian(), true);
        }
        assertEquals(0.08, n.sd(), 0.01);
    }

    @Test
    public void readyGateNeedsTheHoldTime() {
        ReadyGate g = new ReadyGate();
        assertTrue(!g.update(0.0, 1400, 1400));
        assertTrue(!g.update(0.1, 1405, 1400));
        assertTrue(g.update(0.21, 1395, 1400));
        assertTrue(!g.update(0.22, 1300, 1400));
    }
}
