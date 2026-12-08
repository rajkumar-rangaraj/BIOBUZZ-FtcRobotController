package org.firstinspires.ftc.teamcode.lr1.bench;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class LR1BenchScoopJogTest {
    @Test
    public void fineAndCoarseStepsOnTheThousandthGrid() {
        assertEquals(0.511, LR1BenchScoopJog.jog(0.51, false, false, true, false), 1e-12);
        assertEquals(0.509, LR1BenchScoopJog.jog(0.51, false, false, false, true), 1e-12);
        assertEquals(0.52, LR1BenchScoopJog.jog(0.51, true, false, false, false), 1e-12);
        assertEquals("the D-pad wins over the bumpers", 0.50, LR1BenchScoopJog.jog(0.51, false, true, true, false),
                1e-12);
        assertEquals(1.0, LR1BenchScoopJog.jog(0.9995, false, false, true, false), 1e-12);
        assertEquals(0.0, LR1BenchScoopJog.jog(0.0, false, false, false, true), 1e-12);
        assertTrue(Double.isNaN(LR1BenchScoopJog.jog(0.5, false, false, true, true)));
        double p = 0.5;
        for (int i = 0; i < 7; i++) {
            p = LR1BenchScoopJog.jog(p, false, false, true, false);
        }
        assertEquals("no float drift", 0.507, p, 0);
    }

    @Test
    public void theBlockerCalTurnsTwoMarkedPositionsIntoTheConfigNumbers() {
        double perDeg = 1.0 / 270, at0 = 0.02;
        double block = at0 + org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.BLOCKER_V17_BLOCK_DEG * perDeg;
        double retract = at0 + org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.BLOCKER_V17_SPACER.retractDeg * perDeg;
        double[] cal = LR1BenchBlockerV17Cal.calibration(block, retract);
        assertEquals(at0, cal[0], 1e-12);
        assertEquals(perDeg, cal[1], 1e-12);
        assertTrue(LR1BenchBlockerV17Cal.calibration(Double.NaN, retract) == null);
        assertTrue(LR1BenchBlockerV17Cal.calibration(0.3, 0.3) == null);
    }

    @Test
    public void theBlockerCalNeverMovesTheV12CrankAndRefusesGotoOnThePlaceholder() {
        if (!org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.BLOCKER_V17) {
            assertTrue(LR1BenchBlockerV17Cal.gotoRefusal(), LR1BenchBlockerV17Cal.gotoRefusal().contains("no servo"));
        } else if (org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.blockerV17Placeholder()) {
            assertTrue(LR1BenchBlockerV17Cal.gotoRefusal().contains("PLACEHOLDER"));
        }
        assertTrue(org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.blockerV17Placeholder());
    }
}
