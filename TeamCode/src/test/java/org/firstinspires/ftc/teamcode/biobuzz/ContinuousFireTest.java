package org.firstinspires.ftc.teamcode.biobuzz;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ContinuousFireTest {
    private static final double POCKET = 100;
    private static final double DT = 0.05;

    private final ContinuousFire f = new ContinuousFire(POCKET, 0.4, 0.35, 0.25, 0.3);

    @Test
    public void waitsForTheFlywheelOnlyBeforeTheFirstBall() {
        assertEquals(0, f.update(0, 0, false, true, true), 0);
        assertEquals(ContinuousFire.State.WAIT_READY, f.state());
        assertEquals(0.4, f.update(DT, 0, true, true, true), 0);
        int ticks = 0;
        for (int i = 2; i < 40; i++) {                          // the flywheel dips between balls: no stop
            ticks += 20;
            assertEquals(0.4, f.update(i * DT, ticks, i % 3 != 0, true, true), 0);
        }
        assertEquals(7, f.shots());                             // 760 ticks = 7 pockets passed
    }

    @Test
    public void passingAPocketIsAShotEvent() {
        f.update(0, 0, true, true, true);
        f.update(DT, 60, true, true, true);
        assertNull(f.event());
        f.update(2 * DT, 120, true, true, true);
        assertTrue(f.event().startsWith("SHOT 1"));
        assertEquals(200, f.targetTicks(), 0);
    }

    /** 12 Dec night (team: "stops at times"): the aim gate only holds the START of a burst. */
    @Test
    public void theAimGateOnlyHoldsTheStartOfABurst() {
        assertEquals("not aimed yet: no start", 0, f.update(0, 0, true, false, true), 0);
        assertEquals(ContinuousFire.State.WAIT_READY, f.state());
        assertEquals(0.4, f.update(DT, 0, true, true, true), 0);
        int ticks = 0;
        for (int i = 2; i < 30; i++) {                          // the camera drops the CELL now and then: no stop
            ticks += 20;
            assertEquals(0.4, f.update(i * DT, ticks, true, i % 4 != 0, true), 0);
        }
        assertEquals(ContinuousFire.State.FEEDING, f.state());
        f.update(30 * DT, ticks, true, true, false);            // released: the next burst waits for the gate again
        assertEquals(0, f.update(31 * DT, ticks, true, false, true), 0);
    }

    @Test
    public void usesItsOwnPowerNotTunesFeedPower() {
        TeleOpSettings s = new TeleOpSettings();
        s.feedPower = 0.45;
        ContinuousFire c = ContinuousFire.fromSettings(s);
        c.update(0, 0, true, true, true);
        assertEquals(BioBuzzConstants.CONTINUOUS_FIRE_POWER, c.update(DT, 10, true, true, true), 0);
    }

    @Test
    public void aStallBacksOffThenGoesOn() {
        f.update(0, 0, true, true, true);
        assertEquals(0.4, f.update(0.2, 1, true, true, true), 0);
        double p = f.update(0.31, 2, true, true, true);
        assertEquals(-0.35, p, 0);
        assertTrue(f.event().startsWith("JAM 1"));
        assertEquals(-0.35, f.update(0.4, -5, true, true, true), 0);
        assertEquals(0.4, f.update(0.6, -10, true, true, true), 0);   // 0.25 s back-off done
        assertEquals(1, f.jams());
        assertEquals(0, f.shots());                             // backing off never counts a pocket twice
    }

    @Test
    public void losingTheAimMidBurstDoesNotStopTheBackOff() {
        f.update(0, 0, true, true, true);
        f.update(0.2, 1, true, true, true);
        assertEquals(-0.35, f.update(0.31, 2, true, true, true), 0);   // stalled: backing off
        assertEquals(-0.35, f.update(0.35, 0, true, false, true), 0);  // aim lost: the back-off goes on
        assertEquals(0.4, f.update(0.6, -5, true, false, true), 0);    // then forward again, still not aimed
    }

    @Test
    public void releaseAndUnjamStopIt() {
        f.update(0, 0, true, true, true);
        f.update(DT, 50, true, true, true);
        assertEquals(0, f.update(2 * DT, 60, true, true, false), 0);
        assertEquals(ContinuousFire.State.IDLE, f.state());
        f.update(3 * DT, 60, true, true, true);
        assertEquals(0.4, f.update(4 * DT, 60, true, true, true), 0);
        f.reset();                                              // B
        assertEquals(ContinuousFire.State.IDLE, f.state());
        f.update(5 * DT, -150, false, true, false);             // turned back past a boundary: it counts again
        f.update(6 * DT, -150, true, true, true);
        f.update(7 * DT, 10, true, true, true);
        assertEquals(2, f.shots());
    }
}
