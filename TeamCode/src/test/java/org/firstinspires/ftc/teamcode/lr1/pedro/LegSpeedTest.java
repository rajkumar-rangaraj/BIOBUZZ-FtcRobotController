package org.firstinspires.ftc.teamcode.lr1.pedro;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class LegSpeedTest {
    // LR1 5 Dec Foresight Tuner numbers
    private static final double KV = 0.01293443759482668, VF = 77.17020011385875, VS = 59.955363782262886;

    @Test
    public void forwardAndBackKeepTheBaseFraction() {
        assertEquals(0.30, LegSpeed.fraction(0.30, 0, KV, VF, VS, 0.40), 1e-12);
        assertEquals(0.30, LegSpeed.fraction(0.30, Math.PI, KV, VF, VS, 0.40), 1e-12);
    }

    @Test
    public void sidewaysAtThirtyPercentIsRaisedToTheMinimumPower() {
        // 6 Dec tour: 0.30 sideways = 0.0129 x 0.30 x 60 = 0.23 power
        assertEquals(0.233, KV * 0.30 * LegSpeed.topSpeed(Math.PI / 2, VF, VS), 0.001);
        for (double dir : new double[]{Math.PI / 2, -Math.PI / 2}) {
            double f = LegSpeed.fraction(0.30, dir, KV, VF, VS, 0.40);
            assertEquals(0.40, KV * f * LegSpeed.topSpeed(dir, VF, VS), 1e-9);
            assertTrue(f > 0.5 && f < 0.53);
        }
    }

    @Test
    public void fastEnoughSidewaysAndBoostOffAreLeftAlone() {
        assertEquals(0.6, LegSpeed.fraction(0.6, Math.PI / 2, KV, VF, VS, 0.40), 1e-12);
        assertEquals(0.30, LegSpeed.fraction(0.30, Math.PI / 2, KV, VF, VS, 0), 1e-12);
    }

    @Test
    public void mostlyForwardDiagonalIsLeftAloneAndTheFractionNeverPassesOne() {
        assertEquals(0.30, LegSpeed.fraction(0.30, Math.toRadians(30), KV, VF, VS, 0.40), 1e-12);
        assertEquals(1.0, LegSpeed.fraction(0.30, Math.PI / 2, KV, VF, VS, 2.0), 1e-12);
    }

    @Test
    public void topSpeedMatchesPedrosMecanumInterpolation() {
        assertEquals(VF, LegSpeed.topSpeed(0, VF, VS), 1e-9);
        assertEquals(VS, LegSpeed.topSpeed(Math.PI / 2, VF, VS), 1e-9);
    }
}
