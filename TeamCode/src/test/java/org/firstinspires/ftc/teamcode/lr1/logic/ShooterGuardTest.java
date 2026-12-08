package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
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

    /** runs a 2600 RPM spin-up that never turns at full power with this current (A, by time) until the fault */
    private static ShooterGuard noSpeed(java.util.function.DoubleUnaryOperator amps) {
        ShooterGuard g = new ShooterGuard();
        double t = 0;
        while (t < 2 && !g.faulted()) {
            // every 5th loop, every loop while the guard watches (as Shooter.update)
            boolean read = Math.round(t / 0.02) % 5 == 0 || g.watching();
            g.update(t, 1.0, 0, 2600, read ? amps.applyAsDouble(t) : Double.NaN);
            t += 0.02;
        }
        assertTrue(g.faulted());
        return g;
    }

    @Test
    public void noSpeedFaultIsClassifiedFromTheCurrentReadWhilePowered() {
        ShooterGuard power = noSpeed(t -> 0.02);                         // open circuit
        assertEquals(ShooterGuard.Diagnosis.POWER_CABLE, power.diagnosis());
        assertTrue(power.reason(), power.reason().contains("M-SHO") && power.reason().contains("tap Y"));
        // one drop-out in the window = a loose contact on the power side
        assertEquals(ShooterGuard.Diagnosis.POWER_CABLE, noSpeed(t -> t > 0.8 && t < 0.83 ? 0.0 : 6.0).diagnosis());
        // the motor turns (spin-up current falling 7.9 -> 6.6 A) but the encoder says 0
        ShooterGuard enc = noSpeed(t -> 9.2 * (1 - 0.27 * t));
        assertEquals(ShooterGuard.Diagnosis.ENCODER_CABLE, enc.diagnosis());
        assertTrue(enc.reason(), enc.reason().contains("E-SHO"));
        assertEquals(ShooterGuard.Diagnosis.ENCODER_CABLE, noSpeed(t -> 1.2).diagnosis());   // at speed, free
        ShooterGuard jam = noSpeed(t -> 8.8);                            // stalled: high and flat
        assertEquals(ShooterGuard.Diagnosis.JAMMED, jam.diagnosis());
        assertEquals(8.8, jam.faultAmps(), 1e-9);
        assertTrue(jam.reason(), jam.reason().contains("JAMMED"));
        assertEquals(ShooterGuard.Diagnosis.UNKNOWN, noSpeed(t -> Double.NaN).diagnosis());
    }

    @Test
    public void startUpCurrentIsNotPartOfTheDiagnosisAndTheWindowIsOnlyWatchedWhenSlow() {
        // stall current during the start-up allowance, then none: the open circuit is still found
        assertEquals(ShooterGuard.Diagnosis.POWER_CABLE, noSpeed(t -> t < 0.5 ? 9.0 : 0.0).diagnosis());
        ShooterGuard g = new ShooterGuard();
        for (double t = 0; t < 1.0; t += 0.02) {
            g.update(t, 1.0, 2000 * t, 2600, 6.0);                       // spinning up normally
            assertFalse(g.watching());
        }
    }

    @Test
    public void resetReArmsTheGuardAndTheNextSpinUpIsJudgedAfresh() {
        ShooterGuard g = noSpeed(t -> 0.0);
        assertEquals(0, g.update(1.1, 1.0, 0, 2600, Double.NaN), E);
        g.reset();                                                       // Y after reseating M-SHO
        assertEquals(ShooterGuard.Diagnosis.NONE, g.diagnosis());
        assertTrue(Double.isNaN(g.faultAmps()));
        double rpm = 0;
        for (double t = 2; t < 6; t += 0.02) {
            assertEquals("powered again", 1.0, g.update(t, 1.0, rpm, 2600, 5.0), E);
            rpm = Math.min(2600, rpm + 25);
        }
        assertFalse(g.faulted());
        g.reset();
        double t = 10;                                                   // the cable falls out again: a new fault
        g.update(t, 0, 0, 0, Double.NaN);
        while (t < 12 && !g.faulted()) {
            t += 0.02;
            g.update(t, 1.0, 0, 2600, 0.0);
        }
        assertEquals("the start-up allowance counts from the new spin-up", 11.0, t, 0.08);
        assertEquals(ShooterGuard.Diagnosis.POWER_CABLE, g.diagnosis());
    }

    /** full power, 0 RPM, this current, from t until the fault; returns the fault time */
    private static double tripAt(ShooterGuard g, double t, double amps) {
        g.update(t, 0, 0, 0, Double.NaN);
        while (!g.faulted() && t < 1000) {
            t += 0.02;
            g.update(t, 1.0, 0, 2600, amps);
        }
        return t;
    }

    @Test
    public void rearmNeedsALatchedFaultIsBoundedAndNeverReplenished() {
        ShooterGuard g = new ShooterGuard();
        double t = 0;
        g.update(t, 1.0, 0, 2600, 0.0);
        while (!g.faulted() && t < 3) {                      // a Y tap every loop with NO fault latched: ignored
            t += 0.02;
            assertFalse(g.rearm(t));
            g.update(t, 1.0, 0, 2600, 0.0);
        }
        assertTrue("taps never restart the no-speed timer", g.faulted());
        assertEquals(1.0, t, 0.08);
        for (int k = 0; k < g.maxRearms; k++) {
            t += g.rearmPauseS + 0.01;
            assertNull(g.rearmRefusal(t));
            assertTrue(g.rearm(t));
            assertFalse("a second tap does nothing", g.rearm(t));
            t = tripAt(g, t, 0.0);
        }
        assertEquals(0, g.rearmsLeft());
        assertTrue(g.rearmRefusal(t), g.rearmRefusal(t).startsWith("no re-arms left"));
        assertFalse(g.rearm(t + 100));
        assertTrue(g.faulted());
        assertEquals(0, g.update(t + 100, 1.0, 0, 2600, 0.0), E);
    }

    @Test
    public void everyTripRearmsOnlyAfterAPauseWhateverItsLabel() {
        double[] amps = {8.8, 6.0, 0.0};                     // JAMMED, ENCODER_CABLE (a stall < 7.5 A?), POWER_CABLE
        for (double a : amps) {
            ShooterGuard g = new ShooterGuard();
            double t = tripAt(g, 0, a);
            String no = g.rearmRefusal(t + 1);
            assertTrue(g.diagnosis() + ": " + no, no != null && no.contains("wait 4 s"));
            assertFalse(g.rearm(t + 1));
            assertEquals("the refused tap used nothing", g.maxRearms, g.rearmsLeft());
            assertTrue(g.rearm(t + g.rearmPauseS + 0.01));
        }
        ShooterGuard back = new ShooterGuard();              // backwards
        double t = 0;
        while (!back.faulted()) {
            t += 0.02;
            back.update(t, 1.0, -300, 2600, Double.NaN);
        }
        assertFalse(back.rearm(t + 1));
        assertTrue(back.rearm(t + back.rearmPauseS + 0.01));
    }

    @Test
    public void anEncoderThatReportsMotionIsNotAnEncoderCableFault() {
        ShooterGuard g = new ShooterGuard();
        double t = 0;
        while (t < 2 && !g.faulted()) {
            g.update(t, 1.0, 100, 2600, 5.0);               // 100 of 2600 RPM, 5 A
            t += 0.02;
        }
        assertEquals(ShooterGuard.Diagnosis.LOW_SPEED, g.diagnosis());
        assertTrue(g.reason(), g.reason().contains("LOW SPEED"));
    }

    @Test
    public void oneNegativeCountIsNotBackwardsAndARunningOvercurrentHasItsOwnLabel() {
        ShooterGuard g = new ShooterGuard();
        double t = 0;
        while (t < 2 && !g.faulted()) {
            g.update(t, 1.0, -43, 2600, 0.0);               // one count backwards (vibration), no current
            t += 0.02;
        }
        assertEquals(ShooterGuard.Diagnosis.POWER_CABLE, g.diagnosis());
        ShooterGuard back = new ShooterGuard();
        t = 0;
        while (t < 2 && !back.faulted()) {
            back.update(t, 1.0, -60, 2600, 3.0);
            t += 0.02;
        }
        assertEquals(ShooterGuard.Diagnosis.BACKWARDS, back.diagnosis());
        ShooterGuard oc = new ShooterGuard();
        t = 0;
        while (t < 6 && !oc.faulted()) {
            oc.update(t, 0.9, 2500, 2600, 8.5);
            t += 0.02;
        }
        assertEquals(ShooterGuard.Diagnosis.OVERCURRENT, oc.diagnosis());
        assertTrue(oc.reason(), oc.reason().startsWith("SHOOTER CURRENT") && !oc.reason().contains("JAMMED"));
    }
}
