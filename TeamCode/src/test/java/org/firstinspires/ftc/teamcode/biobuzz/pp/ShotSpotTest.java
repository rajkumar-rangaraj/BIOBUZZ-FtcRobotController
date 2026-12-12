package org.firstinspires.ftc.teamcode.biobuzz.pp;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** SHOT SPOT speed / source warning, and the volley speed latch. */
public class ShotSpotTest {

    @Test
    public void savedSpeedOnlyAtTheSpotWithTheAutoSpeed() {
        assertTrue(ShotSpot.useSavedSpeed(true, true, false, false, 40, 38, 6));
        assertFalse("too far from the saved distance", ShotSpot.useSavedSpeed(true, true, false, false, 50, 38, 6));
        assertFalse("D-pad preset wins", ShotSpot.useSavedSpeed(true, true, true, false, 40, 38, 6));
        assertFalse("not aiming", ShotSpot.useSavedSpeed(false, true, false, false, 40, 38, 6));
        assertFalse("another CELL", ShotSpot.useSavedSpeed(true, false, false, false, 40, 38, 6));
        assertFalse("spot given up", ShotSpot.useSavedSpeed(true, true, false, true, 40, 38, 6));
        assertFalse("no distance", ShotSpot.useSavedSpeed(true, true, false, false, Double.NaN, 38, 6));
    }

    @Test
    public void warnsWhenTheSpotWasSavedWithAnotherSource() {
        assertEquals("spot saved with camera", ShotSpot.sourceWarning("camera", "pose"));
        assertNull(ShotSpot.sourceWarning("pose", "pose"));
        assertNull(ShotSpot.sourceWarning("pose", null));
    }

    @Test
    public void downVetoHoldsAfterTheDownCellDropsOutUntilAnUpCell() {
        DownVeto v = new DownVeto();
        assertFalse(v.update(true, false, false));
        assertTrue(v.update(true, true, false));            // only a DOWN CELL in view
        assertTrue("it drops out of view: still held", v.update(true, false, false));
        assertFalse("pose aim back: not this gate's", v.update(false, false, false));
        assertTrue("camera aim again, still no UP CELL", v.update(true, false, false));
        assertFalse("UP CELL acquired", v.update(true, false, true));
        assertFalse(v.update(true, false, false));
    }

    @Test
    public void speedHeldFromThePocketStartUntilItEnds() {
        SpeedLatch l = new SpeedLatch();
        assertEquals(1400, l.update(false, 1400), 0);     // the pocket starts in this loop
        assertEquals("held at the start speed, not this loop's", 1400, l.update(true, 1570), 0);
        assertEquals(1400, l.update(true, 1570), 0);
        assertEquals("between pockets a new speed goes through", 1570, l.update(false, 1570), 0);
        assertEquals(1570, l.update(true, 1400), 0);
    }
}
