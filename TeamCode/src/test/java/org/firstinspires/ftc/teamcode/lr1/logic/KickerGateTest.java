package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/** review round 1: the bench kicker interlock (Kicker Jog, System Check) */
public class KickerGateTest {
    @Test
    public void theKickerRunsOnlyWithTheGateCommandedOpenAndAfterTheOpenDelay() {
        assertEquals("gate LOCKED: no kicker", 0, KickerGate.power(5.0, 0.8, Double.NaN), 0);
        assertEquals("just unlocked: still travelling", 0, KickerGate.power(5.1, 0.8, 5.0), 0);
        assertEquals(0.8, KickerGate.power(5.0 + ManualFeed.OPEN_DELAY_S, 0.8, 5.0), 0);
        assertEquals("backwards too", -0.5, KickerGate.power(6.0, -0.5, 5.0), 0);
        assertEquals(0, KickerGate.power(6.0, Double.NaN, 5.0), 0);
    }
}
