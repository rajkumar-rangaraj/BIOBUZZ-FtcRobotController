package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class StraightProfileTest {
    private static final double E = 1e-9;

    @Test
    public void cruisesThenSlowsAndStopsAtTheTarget() {
        StraightProfile p = new StraightProfile();
        assertEquals(0.45, p.power(0, 72.27), E);
        assertEquals(0.45 * 7.5 / 15.0, p.power(72.27 - 7.5, 72.27), E);   // half-way through the slow zone
        assertEquals(0.12, p.power(72.2, 72.27), E);                       // never too weak to arrive
        assertEquals(0.0, p.power(72.27, 72.27), E);
        assertEquals(0.0, p.power(80, 72.27), E);
    }
}
