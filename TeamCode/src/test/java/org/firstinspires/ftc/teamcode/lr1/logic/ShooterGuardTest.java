package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ShooterGuardTest {
    private static final double E = 1e-9;

    @Test
    public void blockedFlywheelFaultsAfterStartUpPlusHalfASecond() {
        ShooterGuard g = new ShooterGuard();
        double t = 0;
        while (t < 2 && !g.faulted()) {
            g.update(t, 1.0, 50, 2600);                  // full power, 2 % of the target: belt off
            t += 0.02;
        }
        assertTrue(g.faulted());
        assertTrue("start-up allowance respected: " + t, t >= 1.0 - 1e-6);
        assertTrue(t <= 1.05);
        assertEquals(0.0, g.update(t, 1.0, 2600, 2600), E);     // latched
        assertTrue(g.reason().startsWith("SHOOTER"));
        g.reset();
        assertEquals(0.4, g.update(t, 0.4, 2600, 2600), E);
    }

    @Test
    public void normalSpinUpNeverFaults() {
        ShooterGuard g = new ShooterGuard();
        double rpm = 0;
        for (double t = 0; t < 5; t += 0.02) {
            double p = rpm < 2500 ? 1.0 : 0.45;
            assertEquals(p, g.update(t, p, rpm, 2600), E);
            rpm = Math.min(2600, rpm + 25);              // ~2 s to speed
        }
        assertFalse(g.faulted());
    }

    /** abs(measured) used to accept a flywheel spinning the wrong way at full speed */
    @Test
    public void reversedFlywheelFaults() {
        ShooterGuard g = new ShooterGuard();
        double t = 0;
        while (t < 2 && !g.faulted()) {
            g.update(t, 1.0, -2600, 2600);
            t += 0.02;
        }
        assertTrue(g.faulted());
        assertTrue(g.reason().contains("BACKWARDS"));
    }

    @Test
    public void sustainedHighCurrentFaultsButTheSpinUpSurgeDoesNot() {
        ShooterGuard g = new ShooterGuard();
        for (double t = 0; t < 1.4; t += 0.02) {
            g.update(t, 1.0, 2000 * t, 2600, 9.0);          // stall-like current right after the start: allowed
        }
        assertFalse(g.faulted());
        for (double t = 1.4; t < 3.0; t += 0.02) {
            g.update(t, 0.6, 2600, 2600, 3.0);
        }
        assertFalse(g.faulted());
        double t = 3.0;
        while (t < 6 && !g.faulted()) {
            g.update(t, 0.9, 2500, 2600, t % 0.1 < 0.02 ? 8.5 : Double.NaN);   // read every 5th loop
            t += 0.02;
        }
        assertTrue(g.faulted());
        assertTrue(g.reason().startsWith("SHOOTER CURRENT"));
        assertTrue(t < 4.2);
    }

    @Test
    public void lowPowerOrOffIsNotAFault() {
        ShooterGuard g = new ShooterGuard();
        for (double t = 0; t < 3; t += 0.02) {
            g.update(t, 0.3, 0, 2600);                   // low power (coasting / tiny target): not judged
        }
        assertFalse(g.faulted());
    }
}
