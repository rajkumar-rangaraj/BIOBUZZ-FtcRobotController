package org.firstinspires.ftc.teamcode.biobuzz.pp;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.biobuzz.pp.ShotSolver.DistanceSource;
import org.junit.Test;

public class ShotSolverTest {

    @Test
    public void trustedPoseWinsOverTheCamera() {
        DistanceSource s = ShotSolver.distanceSource(true, true, 42.0, 38.0, false, 6);
        assertEquals(DistanceSource.POSE, s);
        assertEquals(42.0, ShotSolver.distance(s, 42.0, 38.0), 1e-9);
        assertEquals("pose", s.label);
    }

    @Test
    public void untrustedPoseFallsBackToTheCamera() {
        DistanceSource s = ShotSolver.distanceSource(true, false, 42.0, 38.0, false, 6);
        assertEquals(DistanceSource.CAMERA_FALLBACK, s);
        assertEquals(38.0, ShotSolver.distance(s, 42.0, 38.0), 1e-9);
        assertEquals("camera (fallback)", s.label);
        assertEquals(DistanceSource.CAMERA_FALLBACK, ShotSolver.distanceSource(true, true, Double.NaN, 38.0, false, 6));
    }

    @Test
    public void nothingKnownGivesNoDistance() {
        assertEquals(DistanceSource.NONE, ShotSolver.distanceSource(true, false, 42.0, Double.NaN, false, 6));
        assertTrue(Double.isNaN(ShotSolver.distance(DistanceSource.NONE, 42.0, 38.0)));
    }

    @Test
    public void flagOffKeepsTheOldCameraFirstOrder() {
        assertEquals(DistanceSource.CAMERA, ShotSolver.distanceSource(false, true, 42.0, 38.0, false, 6));
        assertEquals(DistanceSource.POSE, ShotSolver.distanceSource(false, true, 42.0, Double.NaN, false, 6));
    }

    @Test
    public void freshUpCameraFarOffThePoseWinsUntilTheyAgree() {
        // untracked push: pose 54 in, camera 40 in (TagFix still rejects it as an outlier)
        DistanceSource s = ShotSolver.distanceSource(true, true, 54.0, 40.0, true, 6);
        assertEquals(DistanceSource.CAMERA_DISAGREE, s);
        assertEquals(40.0, ShotSolver.distance(s, 54.0, 40.0), 1e-9);
        assertEquals("camera", s.kind());
        assertEquals(DistanceSource.POSE, ShotSolver.distanceSource(true, true, 44.0, 40.0, true, 6));  // converged
        assertEquals("stale or unconfirmed camera frame: the pose", DistanceSource.POSE,
                ShotSolver.distanceSource(true, true, 54.0, 40.0, false, 6));
    }

    @Test
    public void poseDistanceIsMeasuredFromTheCameraLens() {
        // Robot at the origin, heading 180 (intake toward -X, back + camera toward +X), CELL 50 in away on +X
        ShotSolver.Aim aim = ShotSolver.solve(0, 0, 180, 50, 0, 8, 0, 0);
        assertEquals(42.0, aim.distanceIn, 1e-6);       // the camera sits 8 in behind the centre (CAMERA_BACK_IN)
    }
}
