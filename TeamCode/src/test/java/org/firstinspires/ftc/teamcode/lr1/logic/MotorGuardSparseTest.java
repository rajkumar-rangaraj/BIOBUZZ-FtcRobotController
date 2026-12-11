package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** review 11 Dec (GPT): the over-current timer survives unread loops (callers that read the current every Nth loop) */
public class MotorGuardSparseTest {
    private static final double DT = 0.02;

    @Test
    public void anOverCurrentReadEveryThirdLoopStillTrips() {
        MotorGuard g = new MotorGuard();
        double t = 0;
        for (int i = 0; i < 30 && g.state() != MotorGuard.State.OFF_RETRY; i++, t += DT) {
            g.update(t, 0.8, i % 3 == 0 ? 4.5 : Double.NaN, 500);
        }
        assertEquals(MotorGuard.State.OFF_RETRY, g.state());
        assertEquals("over 4.0 A for 0.3 s", g.lastReason());
        assertEquals(0.3, t, 0.07);
    }

    @Test
    public void aFreshReadingBelowTheCutoffOrNoPowerResetsTheTimer() {
        MotorGuard g = new MotorGuard();
        double t = 0;
        for (int i = 0; i < 100; i++, t += DT) {
            int k = i % 12;                                  // 4.5 A, then 0.2 s later a fresh 2 A reading
            double amps = k == 0 ? 4.5 : k == 10 ? 2.0 : Double.NaN;
            g.update(t, 0.8, amps, 500);
        }
        assertEquals(MotorGuard.State.OK, g.state());

        MotorGuard h = new MotorGuard();
        t = 0;
        for (int i = 0; i < 100; i++, t += DT) {
            int k = i % 12;                                  // 4.5 A, then the command goes to 0 (unread)
            h.update(t, k < 10 ? 0.8 : 0, k == 0 ? 4.5 : Double.NaN, 500);
        }
        assertEquals(MotorGuard.State.OK, h.state());
        assertEquals(0, h.totalTrips());
    }

    /** review 2 (GPT): a high sample on the very loop the command goes to 0 is no trip (the zero is judged first) */
    @Test
    public void aHighSampleOnTheZeroCommandLoopDoesNotTrip() {
        MotorGuard g = new MotorGuard();
        double t = 0;
        for (; t < 0.28; t += DT) {
            g.update(t, 0.8, 4.5, 500);
        }
        for (int i = 0; i < 10; i++, t += DT) {
            assertEquals(0, g.update(t, 0, 4.5, 0), 0);
        }
        assertTrue(g.state() != MotorGuard.State.OFF_RETRY && g.state() != MotorGuard.State.JAM);
        assertEquals(0, g.totalTrips());
    }
}
