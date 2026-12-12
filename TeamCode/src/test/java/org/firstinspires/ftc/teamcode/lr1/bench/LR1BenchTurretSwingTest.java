package org.firstinspires.ftc.teamcode.lr1.bench;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.junit.Test;

public class LR1BenchTurretSwingTest {
    /** 13 Dec: HOME = FRONT - the swing goes 90 deg either side of the mark (0), never past a soft limit */
    @Test
    public void theSwingGoalsAreMinus90AndPlus90AroundTheMark() {
        assertEquals(-90.0, LR1BenchTurretSwing.goalFor(-1), 1e-9);
        assertEquals(90.0, LR1BenchTurretSwing.goalFor(1), 1e-9);
        assertEquals(TurretMath.MIN_DEG, LR1BenchTurretSwing.goalFor(-1), 1e-9);
        assertEquals(TurretMath.MAX_DEG, LR1BenchTurretSwing.goalFor(1), 1e-9);
    }
}