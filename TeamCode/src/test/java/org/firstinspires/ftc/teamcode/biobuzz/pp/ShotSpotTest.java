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
    public void spotDriveStopsOnAStaleRange() {
        assertFalse("pose: never stale", ShotSpot.rangeStale(ShotSolver.DistanceSource.POSE, false));
        assertTrue("kept camera range in the dispute",
                ShotSpot.rangeStale(ShotSolver.DistanceSource.CAMERA_DISAGREE, false));
        assertFalse(ShotSpot.rangeStale(ShotSolver.DistanceSource.CAMERA_DISAGREE, true));
        assertTrue("fallback, old frame", ShotSpot.rangeStale(ShotSolver.DistanceSource.CAMERA_FALLBACK, false));
        assertFalse(ShotSpot.rangeStale(ShotSolver.DistanceSource.CAMERA_FALLBACK, true));
        assertTrue(ShotSpot.rangeStale(ShotSolver.DistanceSource.NONE, true));
    }

    @Test
    public void downVetoHoldsAcrossModesUntilAnUpCell() {
        DownVeto v = new DownVeto();
        assertFalse(v.update(false, false));
        assertTrue(v.update(true, false));                  // camera fallback: only a DOWN CELL in view
        assertTrue("it drops out of view: still held", v.update(false, false));
        assertTrue("pose back, target UP not known yet: still held", v.update(false, false));
        assertFalse("UP CELL acquired", v.update(false, true));
        assertTrue("pose aim at a target marked DOWN", v.update(true, false));
        assertFalse(v.update(false, true));
    }

    @Test
    public void cancelMidPocketKeepsTheTargetAndFlywheelUntilThePocketEnds() {
        SpeedLatch l = new SpeedLatch();
        l.update(SpeedLatch.hold(true, false, false), 1400);
        assertEquals(1400, l.update(SpeedLatch.hold(true, true, false), 1400), 0);
        // RB cancel: volley off, the pocket still turns, the X/volley aim is gone and the pre-spin target moved
        assertTrue(SpeedLatch.hold(false, true, false));
        assertEquals(1400, l.update(SpeedLatch.hold(false, true, false), 1300), 0);
        assertTrue(SpeedLatch.spin(false, true, false));
        assertFalse("pocket done: stop", SpeedLatch.spin(false, false, false));
        assertFalse(SpeedLatch.hold(false, false, true));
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
