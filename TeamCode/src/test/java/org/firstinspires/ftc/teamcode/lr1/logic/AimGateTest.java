package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class AimGateTest {

    @Test
    public void aimedOnlyAfterHoldingInsideTheTolerance() {
        AimGate g = new AimGate();
        assertFalse(g.update(0.0, 170, 180));                  // 10 deg off
        assertFalse(g.update(0.1, 178.5, 180));                // inside, not held yet
        assertFalse(g.update(0.25, 179, 180));
        assertTrue(g.update(0.31, 179.2, 180));                // 0.21 s inside
        assertFalse(g.update(0.35, 176, 180));                 // swung out: restart
        assertFalse(g.update(0.40, 180.5, 180));
        assertTrue(g.update(0.61, 180.5, 180));
    }

    @Test
    public void unzeroedTurretIsNeverAimed() {
        AimGate g = new AimGate();
        for (double t = 0; t < 1; t += 0.02) {
            assertFalse(g.update(t, Double.NaN, 180));
        }
    }
}
