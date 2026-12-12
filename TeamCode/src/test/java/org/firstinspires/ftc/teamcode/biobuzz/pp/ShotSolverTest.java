package org.firstinspires.ftc.teamcode.biobuzz.pp;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.biobuzz.pp.ShotSolver.DistanceSource;
import org.junit.Test;

public class ShotSolverTest {

    @Test
    public void trustedPoseWinsOverTheCamera() {
        DistanceSource s = ShotSolver.distanceSource(true, true, 42.0, 38.0, false);
        assertEquals(DistanceSource.POSE, s);
        assertEquals(42.0, ShotSolver.distance(s, 42.0, 38.0), 1e-9);
        assertEquals("pose", s.label);
    }

    @Test
    public void untrustedPoseFallsBackToTheCamera() {
        DistanceSource s = ShotSolver.distanceSource(true, false, 42.0, 38.0, false);
        assertEquals(DistanceSource.CAMERA_FALLBACK, s);
        assertEquals(38.0, ShotSolver.distance(s, 42.0, 38.0), 1e-9);
        assertEquals("camera (fallback)", s.label);
        assertEquals(DistanceSource.CAMERA_FALLBACK, ShotSolver.distanceSource(true, true, Double.NaN, 38.0, false));
    }

    @Test
    public void nothingKnownGivesNoDistance() {
        assertEquals(DistanceSource.NONE, ShotSolver.distanceSource(true, false, 42.0, Double.NaN, false));
        assertTrue(Double.isNaN(ShotSolver.distance(DistanceSource.NONE, 42.0, 38.0)));
    }

    @Test
    public void flagOffKeepsTheOldCameraFirstOrder() {
        assertEquals(DistanceSource.CAMERA, ShotSolver.distanceSource(false, true, 42.0, 38.0, false));
        assertEquals(DistanceSource.POSE, ShotSolver.distanceSource(false, true, 42.0, Double.NaN, false));
    }

    @Test
    public void freshUpCameraFarOffThePoseWinsUntilTheyAgree() {
        // untracked push: pose 54 in, camera 40 in (TagFix still rejects it as an outlier)
        RangeDisagree r = new RangeDisagree(6, 3, 3, 0.5, 2.0);
        assertFalse("stale or unconfirmed camera frame: the pose", r.update(0, true, 54, 40, false, true));
        assertTrue(r.update(0, true, 54, 40, true, true));
        DistanceSource s = ShotSolver.distanceSource(true, true, 54.0, 40.0, true);
        assertEquals(DistanceSource.CAMERA_DISAGREE, s);
        assertEquals(40.0, ShotSolver.distance(s, 54.0, 40.0), 1e-9);
        assertEquals("camera", s.kind());
        assertEquals(DistanceSource.POSE, ShotSolver.distanceSource(true, true, 54.0, 40.0, false));
    }

    @Test
    public void backToThePoseOnlyAfterThreeAgreeingFrames() {
        RangeDisagree r = new RangeDisagree(6, 3, 3, 0.5, 2.0);
        assertTrue(r.update(0, true, 47, 40, true, true));     // 7 in: camera
        assertTrue("5 in: inside the 6 but not under 3", r.update(0, true, 45, 40, true, true));
        assertTrue(r.update(0, true, 42, 40, true, true));     // agree 1
        assertTrue("same frame again doesn't count", r.update(0, true, 42, 40, true, false));
        assertTrue(r.update(0, true, 42, 40, true, true));     // agree 2
        assertTrue("a far frame restarts the count", r.update(0, true, 44, 40, true, true));
        assertTrue(r.update(0, true, 42, 40, true, true));
        assertTrue(r.update(0, true, 42, 40, true, true));
        assertFalse(r.update(0, true, 42, 40, true, true));    // 3 in a row: pose
        assertFalse("5 in doesn't switch back", r.update(0, true, 45, 40, true, true));
        assertTrue(r.update(0, true, 47, 40, true, true));
        assertFalse("pose not trusted: reset", r.update(0, false, 47, 40, true, true));
        assertFalse(r.update(0, true, 45, 40, true, true));
    }

    @Test
    public void missedFrameKeepsTheCameraRangeThenHoldsUntilTheCameraIsBack() {
        RangeDisagree r = new RangeDisagree(6, 3, 3, 0.5, 2.0);
        assertTrue(r.update(0.0, true, 54, 40, true, true));          // push: camera 40
        assertTrue("missed frame: still the camera", r.update(0.3, true, 54, Double.NaN, false, false));
        assertEquals(40, r.rangeIn(), 0);
        assertFalse(r.disputed(0.3));
        assertTrue("never the disputed pose", r.update(0.6, true, 54, Double.NaN, false, false));
        assertTrue("0.6 s without the camera: hold", r.disputed(0.6));
        assertTrue(r.update(0.7, true, 54, 41, true, true));           // a fresh camera range
        assertFalse(r.disputed(0.7));
        assertEquals(41, r.rangeIn(), 0);
    }

    @Test
    public void disputeExpiresAfterTheMaxHoldThenThePose() {
        RangeDisagree r = new RangeDisagree(6, 3, 3, 0.5, 2.0);
        assertTrue(r.update(0.0, true, 54, 40, true, true));
        assertTrue(r.update(2.4, true, 54, Double.NaN, false, false));
        assertTrue(r.disputed(2.4));
        assertFalse(r.expired());
        assertFalse("2.5 s + : the pose again", r.update(2.6, true, 54, Double.NaN, false, false));
        assertTrue(r.expired());
        assertFalse(r.disputed(2.6));
        assertFalse(r.update(2.7, true, 54, Double.NaN, false, false));
        assertFalse("logged once", r.expired());
    }

    @Test
    public void afterAnExpiredDisputeTheSpotDriveWaitsForAgreeingFramesOrTheDriver() {
        RangeDisagree r = new RangeDisagree(6, 3, 3, 0.5, 2.0);
        r.update(0.0, true, 54, 40, true, true);
        assertFalse(r.update(2.6, true, 54, Double.NaN, false, false));     // expired: the pose for the speed
        assertTrue("spot drive still stopped", r.spotUnverified());
        r.update(2.7, true, 44, 40, true, true);                           // 4 in: not agreeing
        r.update(2.8, true, 42, 40, true, true);
        r.update(2.9, true, 42, 40, true, true);
        assertTrue(r.spotUnverified());
        r.update(3.0, true, 42, 40, true, true);                           // 3 agreeing frames in a row
        assertFalse(r.spotUnverified());
        r.update(3.1, true, 54, 40, true, true);
        r.update(6.0, true, 54, Double.NaN, false, false);
        assertTrue(r.spotUnverified());
        r.driverTookOver();
        assertFalse(r.spotUnverified());
    }

    @Test
    public void poseDistanceIsMeasuredFromTheCameraLens() {
        // Robot at the origin, heading 180 (intake toward -X, back + camera toward +X), CELL 50 in away on +X
        ShotSolver.Aim aim = ShotSolver.solve(0, 0, 180, 50, 0, 8, 0, 0);
        assertEquals(42.0, aim.distanceIn, 1e-6);       // the camera sits 8 in behind the centre (CAMERA_BACK_IN)
    }
}
