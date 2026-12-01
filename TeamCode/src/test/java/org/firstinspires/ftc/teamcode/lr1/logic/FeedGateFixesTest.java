package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** review 1 Dec fixes: credible dips, NaN readiness, gentle G407 count lowering, D-pad with a pending check */
public class FeedGateFixesTest {

    @Test
    public void readyGateRejectsNanAndAllowsOneEncoderCount() {
        ReadyGate g = new ReadyGate();
        g.tolFrac = 0.015;
        g.tolAbs = 60.0 / 28.0;
        g.holdS = 0.06;
        g.update(0.00, 2600, 2600);
        assertFalse(g.update(0.10, Double.NaN, 2600));
        assertFalse("NaN restarted the hold", g.update(0.12, 2600, 2600));
        assertTrue(g.update(0.20, 2600 * 1.015 + 2.0, 2600));
        assertFalse(g.update(0.22, 2600 * 1.015 + 2.3, 2600));
        assertFalse(g.update(0.30, 2600, Double.NaN));
    }

    @Test
    public void aConfirmedLowStallReadingLowersHeldOnlyAfterARecheck() {
        G407Counter c = new G407Counter();
        c.setHeld(3);
        c.onPackReading(1.0, 1);                            // not a stall reading: never lowers
        assertEquals(3, c.held());
        c.setHeld(3);
        c.onPackReading(2.0, 1, true);                      // first low stall: stop + recheck
        assertEquals(3, c.held());
        assertTrue(c.packCheckWanted());
        assertEquals(0.0, c.rollerPower(2.0, true), 1e-9);
        c.onPackReading(2.5, 1, true);                      // the recheck agrees
        assertEquals(1, c.held());
        assertTrue(c.packAgrees());
        c.onPackReading(3.0, 0, true);
        c.onCountEdge(3.1);                                 // something happened in between: start again
        c.onPackReading(3.5, 0, true);
        assertEquals(2, c.held());
    }

    @Test
    public void dpadCountFixDoesNotRestartTheRollersWhileACheckIsPending() {
        G407Counter c = new G407Counter();
        c.onGrip(1.0, 1);
        assertTrue(c.packCheckWanted());
        c.setHeld(0);
        assertEquals(0.0, c.rollerPower(1.1, true), 1e-9);
        c.onPackReading(1.2, 0);
        assertEquals(0.8, c.rollerPower(1.3, true), 1e-9);
    }

    // ---- review 2 Dec ----

    @Test
    public void readyBandIncludesOneEncoderCountOfAFiftyMsWindow() {
        assertEquals(42.857, org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.SHOOTER_READY_TOL_ABS_RPM, 0.01);
        assertTrue(ReadyGate.shooterInBand(2600 + 39 + 42, 2600));
        assertFalse(ReadyGate.shooterInBand(2600 + 39 + 44, 2600));
        assertFalse(ReadyGate.shooterInBand(Double.NaN, 2600));
        // a steady wheel whose reading jumps one count either way stays ready
        ReadyGate g = new ReadyGate();
        g.tolFrac = org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.SHOOTER_READY_TOL;
        g.tolAbs = org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.SHOOTER_READY_TOL_ABS_RPM;
        g.holdS = 0.06;
        boolean ready = false;
        for (int i = 0; i < 20; i++) {
            ready = g.update(i * 0.02, 2600 + (i % 2 == 0 ? 42.8 : -42.8), 2600);
        }
        assertTrue(ready);
    }

    @Test
    public void oneCountOfJitterIsNeverABall() {
        DipDetector d = new DipDetector();
        double t = 0;
        for (int i = 0; i < 100; i++, t += 0.02) {
            assertFalse(d.update(t, 2600 + (i % 3 == 0 ? 42.9 : i % 3 == 1 ? -42.9 : 0), true, 2600));
        }
    }
}
