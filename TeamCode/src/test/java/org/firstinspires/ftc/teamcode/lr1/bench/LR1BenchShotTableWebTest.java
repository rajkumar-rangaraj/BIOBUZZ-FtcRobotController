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
        // NO_GATE always-on kicker: stopped by an aim block
        assertEquals(0.9, ShootRig.kickPower(true, true, false, null, 0.9), 1e-9);
        assertEquals(0, ShootRig.kickPower(true, true, false, "aim error 5.0 deg > 2.0", 0.9), 1e-9);
        assertEquals(0, ShootRig.kickPower(false, true, false, null, 0.9), 1e-9);
        // gated: an aborted volley (STOPPING) keeps its kicker until the feed is still, block or not
        assertEquals(0.9, ShootRig.kickPower(true, false, true, "aim error 5.0 deg > 2.0", 0.9), 1e-9);
        assertEquals(0, ShootRig.kickPower(true, false, false, null, 0.9), 1e-9);
        assertEquals(0.9, ShootRig.noGateFeedPower(true, true, null, 0.9), 1e-9);
        assertEquals(0, ShootRig.noGateFeedPower(true, true, "CELL out of turret reach", 0.9), 1e-9);
        assertEquals(0, ShootRig.noGateFeedPower(true, false, null, 0.9), 1e-9);
        assertEquals(0, ShootRig.noGateFeedPower(false, true, null, 0.9), 1e-9);
    }

    /** rounds 4 + 5: an aim error blocks at once, but a feed in progress gets 0.2 s; hard reasons at once */
    @Test
    public void theAimBlockGivesOnlyAFeedInProgressAPoint2SecondGrace() {
        LR1BenchShotTableWeb.AimBlock b = new LR1BenchShotTableWeb.AimBlock(0.2);
        assertEquals("not aimed yet", b.update(0.0, null, false));
        assertEquals("not aimed yet", b.update(0.1, null, false));
        assertNull("aimed 0.2 s", b.update(0.2, null, false));
        assertNull("feeding: one loop of jitter", b.update(0.22, "aim error 2.5 deg > 2.0", true));
        assertNull(b.update(0.24, null, true));
        assertNull(b.update(0.26, "aim error 3.0 deg > 2.0", true));
        assertNull(b.update(0.40, "aim error 3.0 deg > 2.0", true));
        assertTrue(b.update(0.46, "aim error 3.0 deg > 2.0", true).startsWith("aim error"));
        assertTrue("still blocked", b.update(0.50, null, false) != null);
        assertNull(b.update(0.70, null, false));
        assertTrue("not feeding: no grace", b.update(0.72, "aim error 2.5 deg > 2.0", false).startsWith("aim error"));
        assertTrue("hard reason: at once", b.update(1.20, "turret angle not trusted (no zero or a turret fault)", true)
                .startsWith("turret angle not trusted"));
    }

    /** round 5: auto-aim switched on (or the bearing jumped) with the turret 60 deg off: blocked at once, no 0.2 s window */
    @Test
    public void aResetBlocksAtOnceUntilAimedAgain() {
        LR1BenchShotTableWeb.AimBlock b = new LR1BenchShotTableWeb.AimBlock(0.2);
        b.update(0.0, null, false);
        assertNull("manual mode: allowed", b.update(0.3, null, false));
        b.reset("auto-aim just switched on - aiming");
        String r = b.update(0.32, LR1BenchShotTableWeb.aimInhibit(true, 60, 0, 2.0), true);
        assertTrue(r, r.startsWith("aim error 60.0"));
        assertTrue(b.update(0.34, null, true) != null);
        assertNull("aimed 0.2 s", b.update(0.54, null, true));
        b.reset("the CELL bearing jumped - aiming");
        assertEquals("the CELL bearing jumped - aiming", b.update(0.56, null, true));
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
