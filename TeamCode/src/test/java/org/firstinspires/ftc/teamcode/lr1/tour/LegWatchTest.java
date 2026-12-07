package org.firstinspires.ftc.teamcode.lr1.tour;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class LegWatchTest {
    private final LegWatch w = new LegWatch(4.0, 1.5, 1.0, 3.0);

    @Test
    public void slowButSteadyIsNeverStuck() {
        w.start(0, 59);
        for (double t = 0; t < 22; t += 0.05) {                 // the 6 Dec sideways leg: 2.7 in/s for 22 s
            assertEquals(LegWatch.Verdict.MOVING, w.update(t, 59 - 2.7 * t));
        }
    }

    @Test
    public void noProgressFarFromTheStopIsStuckOnlyAfterTheLongWindow() {
        w.start(0, 21);
        assertEquals(LegWatch.Verdict.MOVING, w.update(2.0, 20.2));   // the old 2 s / 1 in rule fired here
        assertEquals(LegWatch.Verdict.MOVING, w.update(3.9, 20.2));
        assertEquals(LegWatch.Verdict.STUCK, w.update(4.0, 20.2));
    }

    @Test
    public void jitterAndSidewaysWanderAreNotProgress() {
        w.start(0, 21);
        w.update(1.0, 20.5);
        w.update(2.0, 21.4);
        assertEquals(LegWatch.Verdict.STUCK, w.update(4.0, 20.3));
    }

    @Test
    public void stalledJustShortOfTheStopIsShort() {
        w.start(0, 24);
        w.update(1.0, 10);
        w.update(2.0, 2.0);
        assertEquals(LegWatch.Verdict.MOVING, w.update(3.4, 2.0));
        assertEquals(LegWatch.Verdict.SHORT, w.update(3.5, 2.0));
    }
}
