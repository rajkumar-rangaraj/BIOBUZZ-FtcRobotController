package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ShotTableTest {
    @Test
    public void exactPointsAndInterpolation() {
        ShotTable s = ShotTable.lr1();
        assertEquals(2686, s.rpmAt(42), 1e-9);
        assertEquals(2601, s.rpmAt(48), 1e-9);
        assertEquals(2658, s.rpmAt(66), 1e-9);
        assertEquals((2686 + 2601) / 2.0, s.rpmAt(45), 1e-9);
        assertEquals(2594 + (2612 - 2594) * 0.25, s.rpmAt(55.5), 1e-9);
    }

    @Test
    public void clampsOutsideTheTable() {
        ShotTable s = ShotTable.lr1();
        assertEquals(2686, s.rpmAt(10), 1e-9);
        assertEquals(2658, s.rpmAt(200), 1e-9);
        assertTrue(Double.isNaN(s.rpmAt(Double.NaN)));
        assertFalse(s.inRange(30));
        assertTrue(s.inRange(50));
    }

    @Test
    public void rpmTicksConversion() {
        assertEquals(1400.0, ShotTable.rpmToTicksPerS(3000), 1e-9);    // 28 ticks / rev
        assertEquals(3000.0, ShotTable.ticksPerSToRpm(1400), 1e-9);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsUnsortedTables() {
        new ShotTable(new double[]{1, 3, 2}, new double[]{1, 2, 3});
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsMismatchedTables() {
        new ShotTable(new double[]{1, 2}, new double[]{1});
    }

    @Test
    public void singlePointTable() {
        ShotTable s = new ShotTable(new double[]{50}, new double[]{2700});
        assertEquals(2700, s.rpmAt(10), 1e-9);
        assertEquals(2700, s.rpmAt(90), 1e-9);
    }
}
