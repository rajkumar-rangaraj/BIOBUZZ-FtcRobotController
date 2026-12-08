package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/** v17 item 5 at the motor-write layer (review G4): judged on the reading taken under FORWARD power in this write */
public class ForwardCapTest {
    @Test
    public void offIsAPassThroughAndOnCutsAForwardPushOnItsOwnFreshReading() {
        ForwardCap c = new ForwardCap();
        assertEquals("NaN cap = v12.1", 0.4, c.apply(0, 0.4, 9.0, 0.4), 0);
        c.capA = 3.0;
        assertEquals(0.4, c.apply(0, 0.4, 2.9, 0.4), 0);
        assertEquals("3.1 A under forward power: cut in this write", 0, c.apply(0.02, 0.4, 3.1, 0.4), 0);
        assertEquals("rests", 0, c.apply(0.2, 0.4, Double.NaN, 0), 0);
        assertEquals(0.4, c.apply(0.33, 0.4, Double.NaN, 0), 0);
        assertEquals("a high reading under REVERSE power is not a forward cap", 0.4, c.apply(1.0, 0.4, 3.5, -0.2), 0);
        assertEquals("reverse is never cut", -0.4, c.apply(1.02, -0.4, 5.0, 0.4), 0);
    }
}
