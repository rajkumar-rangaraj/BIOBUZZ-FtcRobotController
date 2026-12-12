package org.firstinspires.ftc.teamcode.lr1.bench;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class LR1BenchShotTableWebTest {
    @Test
    public void dpadStepsOnePressedButtonOnly() {
        assertEquals(25, LR1BenchShotTableWeb.padStep(true, false, false, false));
        assertEquals(-25, LR1BenchShotTableWeb.padStep(false, true, false, false));
        assertEquals(5, LR1BenchShotTableWeb.padStep(false, false, true, false));
        assertEquals(-5, LR1BenchShotTableWeb.padStep(false, false, false, true));
        assertEquals(0, LR1BenchShotTableWeb.padStep(false, false, false, false));
        assertEquals("two at once = nothing", 0, LR1BenchShotTableWeb.padStep(true, false, true, false));
    }

    /** review 13 Dec: in auto-aim mode FIRE / RB only with the turret on the CELL */
    @Test
    public void autoAimBlocksFireWhenTheCellIsOutOfReachOrNotAimedYet() {
        double tol = LR1BenchShotTableWeb.AIM_TOL_DEG;
        assertNull("manual aim: never blocked", LR1BenchShotTableWeb.aimInhibit(false, -100, 80, tol));
        String r = LR1BenchShotTableWeb.aimInhibit(true, -100, 80, tol);   // legalAim -> +90: 170 deg off the CELL
        assertTrue(r, r.contains("out of turret reach") && r.contains("-100"));
        r = LR1BenchShotTableWeb.aimInhibit(true, 30, 25, tol);
        assertTrue(r, r.contains("aim error 5.0"));
        assertNull(LR1BenchShotTableWeb.aimInhibit(true, 30, 29, tol));
        assertNull("across 0", LR1BenchShotTableWeb.aimInhibit(true, 359, 0.5, tol));
        assertTrue(LR1BenchShotTableWeb.aimInhibit(true, Double.NaN, 0, tol).contains("no aim solution"));
        assertTrue(LR1BenchShotTableWeb.aimInhibit(true, 10, Double.NaN, tol).contains("not trusted"));
    }

    /** review 13 Dec: an aim block also stops the NO_GATE always-on kicker and the FEED continuous indexer */
    @Test
    public void anAimBlockStopsTheKickerAndTheContinuousFeed() {
        assertEquals(0.9, ShootRig.kickPower(true, true, null, 0.9), 1e-9);
        assertEquals(0, ShootRig.kickPower(true, true, "aim error 5.0 deg > 2.0", 0.9), 1e-9);
        assertEquals(0, ShootRig.kickPower(false, true, null, 0.9), 1e-9);
        assertEquals(0.9, ShootRig.noGateFeedPower(true, true, null, 0.9), 1e-9);
        assertEquals(0, ShootRig.noGateFeedPower(true, true, "CELL out of turret reach", 0.9), 1e-9);
        assertEquals(0, ShootRig.noGateFeedPower(true, false, null, 0.9), 1e-9);
        assertEquals(0, ShootRig.noGateFeedPower(false, true, null, 0.9), 1e-9);
    }

    @Test
    public void shotResultMarksOneButtonOnly() {
        assertEquals("HIGH", LR1BenchShotTableWeb.MARKS[LR1BenchShotTableWeb.markCode(true, false, false, false)]);
        assertEquals("LOW", LR1BenchShotTableWeb.MARKS[LR1BenchShotTableWeb.markCode(false, true, false, false)]);
        assertEquals("IN", LR1BenchShotTableWeb.MARKS[LR1BenchShotTableWeb.markCode(false, false, true, false)]);
        assertEquals("SIDE", LR1BenchShotTableWeb.MARKS[LR1BenchShotTableWeb.markCode(false, false, false, true)]);
        assertEquals(0, LR1BenchShotTableWeb.markCode(false, false, false, false));
        assertEquals(0, LR1BenchShotTableWeb.markCode(true, false, true, false));
    }
}
