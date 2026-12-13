package org.firstinspires.ftc.teamcode.biobuzz.pp;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class VolleyFireTest {

    /** 12 Dec night (coach): RB held = fire, let go = stop at once. */
    @Test
    public void holdFiresWhileHeldAndStopsOnRelease() {
        VolleyFire v = new VolleyFire(3, 8, true);
        assertFalse(v.update(0.0, false, false, 0, false, false));
        assertTrue("held: starts", v.update(0.1, true, false, 0, false, false));
        assertTrue("still held, past the tap-mode time limit", v.update(20.0, true, false, 0, true, false));
        assertFalse("let go: stops", v.update(20.1, false, false, 1, false, false));
        assertEquals(VolleyFire.Stop.RELEASE, v.lastStop());
        assertTrue("held again: a new volley", v.update(20.2, true, false, 1, false, false));
    }

    /** Stopped while RB is still held (empty, B, jam): nothing restarts until RB is let go and pressed again. */
    @Test
    public void holdNeedsAReleaseAfterAStopWhileHeld() {
        VolleyFire v = new VolleyFire(3, 8, true);
        v.update(0.0, true, false, 0, false, false);
        assertFalse("empty", v.update(1.0, true, false, 3, false, false));
        assertEquals(VolleyFire.Stop.EMPTY, v.lastStop());
        assertFalse("still held: no restart", v.update(1.1, true, false, 3, false, false));
        assertFalse(v.update(1.2, false, false, 3, false, false));
        assertTrue("pressed again", v.update(1.3, true, false, 3, false, false));
        assertFalse("B stops it", v.update(1.4, true, true, 3, false, false));
        assertEquals(VolleyFire.Stop.CANCEL, v.lastStop());
        assertFalse("B let go, RB still held: no restart", v.update(1.5, true, false, 3, false, false));
    }

    /** PP_FIRE_ON_HOLD = false: today's tap-to-volley. */
    @Test
    public void tapModeIsUnchanged() {
        VolleyFire v = new VolleyFire(3, 8, false);
        assertTrue(v.update(0.0, true, false, 0, false, false));
        assertTrue("no holding needed", v.update(0.1, false, false, 0, false, false));
        assertFalse("tap again: stops", v.update(0.2, true, false, 0, false, false));
        assertEquals(VolleyFire.Stop.TAP, v.lastStop());
        assertTrue(v.update(1.0, true, false, 0, false, false));
        assertFalse("time limit", v.update(9.1, false, false, 0, false, false));
        assertEquals(VolleyFire.Stop.TIMEOUT, v.lastStop());
    }
}
