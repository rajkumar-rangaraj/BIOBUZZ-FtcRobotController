package org.firstinspires.ftc.teamcode.lr1.bench;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class LR1BenchShotTableWebTest {
    @Test
    public void dpadStepsOnePressedButtonOnly() {
        assertEquals(50, LR1BenchShotTableWeb.padStep(true, false, false, false));
        assertEquals(-50, LR1BenchShotTableWeb.padStep(false, true, false, false));
        assertEquals(25, LR1BenchShotTableWeb.padStep(false, false, true, false));
        assertEquals(-25, LR1BenchShotTableWeb.padStep(false, false, false, true));
        assertEquals(0, LR1BenchShotTableWeb.padStep(false, false, false, false));
        assertEquals("two at once = nothing", 0, LR1BenchShotTableWeb.padStep(true, false, true, false));
    }
}
