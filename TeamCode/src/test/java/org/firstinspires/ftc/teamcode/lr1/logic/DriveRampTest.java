package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class DriveRampTest {
    private static final double E = 1e-9;

    @Test
    public void speedingUpIsLimitedAndKeepsTheDirection() {
        DriveRamp r = new DriveRamp();
        r.ratePerS = 3.0;
        assertEquals(0.0, r.apply(0.0, new double[]{0.5, 0.25, -0.5, 0})[0], E);   // first call: from rest
        double[] p = r.apply(0.05, new double[]{0.5, 0.25, -0.5, 0});              // 3/s x 0.05 s = 0.15
        assertEquals(0.15, p[0], E);
        assertEquals(0.075, p[1], E);
        assertEquals(-0.15, p[2], E);
        r.apply(0.15, new double[]{0.5, 0.25, -0.5, 0});
        assertEquals(0.5, r.apply(0.25, new double[]{0.5, 0.25, -0.5, 0})[0], E);  // full after ~0.17 s
    }

    @Test
    public void stoppingIsImmediate() {
        DriveRamp r = new DriveRamp();
        r.ratePerS = 3.0;
        r.apply(0.0, new double[]{0, 0, 0, 0});
        r.apply(1.0, new double[]{0.6, 0.6, 0.6, 0.6});
        assertEquals(0.0, r.apply(1.02, new double[]{0, 0, 0, 0})[0], E);
        assertEquals(0.03, r.apply(1.03, new double[]{0.6, 0.6, 0.6, 0.6})[0], E);   // starts again from 0
    }
}
