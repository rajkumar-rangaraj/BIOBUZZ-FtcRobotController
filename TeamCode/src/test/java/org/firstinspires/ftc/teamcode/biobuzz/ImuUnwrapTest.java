package org.firstinspires.ftc.teamcode.biobuzz;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class ImuUnwrapTest {

    /** This robot's IMU: its yaw reads 180 off while past +-90 (as in the diag logs). */
    private static double flippedImu(double trueDeg) {
        return Math.abs(trueDeg) > 90 ? MecanumMath.normalizeDegrees(trueDeg + 180) : trueDeg;
    }

    /** OLD AUTO's 0 -> 130 -> 0 turns cross +-90 (review 12 Dec): the unwrapped heading follows the real one. */
    @Test
    public void oldAutoTurnsAcrossTheFlipAreFollowed() {
        double raw0 = 37;                                       // the IMU's own zero is anywhere
        ImuUnwrap u = new ImuUnwrap(0);
        u.update(raw0);
        double h = 0;
        for (double target : new double[]{130, 0, -130, 0}) {
            while (Math.abs(target - h) > 1e-9) {
                h += Math.signum(target - h) * Math.min(12, Math.abs(target - h));   // ~12 deg per loop (fast turn)
                double raw = MecanumMath.normalizeDegrees(raw0 + flippedImu(h));
                assertEquals("at " + h, h, u.update(raw), 1e-6);
            }
        }
        assertEquals(0, u.heading(), 1e-6);
    }

    @Test
    public void aFlipBackAndForthWhileStillIsNoTurn() {
        ImuUnwrap u = new ImuUnwrap(130);
        u.update(-50);
        assertEquals(130, u.update(130), 1e-9);                 // flipped
        assertEquals(130, u.update(-50), 1e-9);                 // flipped back
        assertEquals(125, u.update(-55), 1e-9);                 // a real 5 deg turn
    }

    /** GPT review 12 Dec: a NaN (or infinite) read used to make the heading NaN for good. */
    @Test
    public void aBadReadIsSkipped() {
        ImuUnwrap u = new ImuUnwrap(0);
        u.update(0);
        assertEquals(10, u.update(10), 1e-9);
        assertEquals(10, u.update(Double.NaN), 1e-9);
        assertEquals(20, u.update(20), 1e-9);
        assertEquals(20, u.update(Double.POSITIVE_INFINITY), 1e-9);
        assertEquals(30, u.update(30), 1e-9);
    }
}
