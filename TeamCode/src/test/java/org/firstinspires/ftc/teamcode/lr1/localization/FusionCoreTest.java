package org.firstinspires.ftc.teamcode.lr1.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class FusionCoreTest {
    private static final CameraGeometry.Mount M = CameraGeometry.standard();
    private static final double H = Math.toRadians(-90);           // RED start: facing the audience
    private static final double TRUE_X = 59.3, TRUE_Y = 11.4;       // near the RED start
    private static final double[] CELL_A = FusionCore.cellPlaces(true)[0];
    private static final double CELL_Z = LocalizationConfig.CELL_UP_HEIGHT_IN;

    private double t = 0;

    /** 0.5 s of a still robot at (x, y) as the Pinpoint reports it */
    private FusionCore still(double ppX, double ppY, double turretDeg) {
        FusionCore c = FusionCore.standard();
        for (int i = 0; i < 25; i++) {
            t += 0.02;
            c.onPinpoint(t, ppX, ppY, H, 0, 0, 0, true, turretDeg, 0);
        }
        return c;
    }

    private Sighting see(double trueX, double trueY, double h, double turretDeg, double[] cell, double cellZ, int tags,
                         double frameT) {
        double[] s = CameraGeometry.expectedSensor(M, trueX, trueY, h, turretDeg, cell[0], cell[1], cellZ);
        return new Sighting("RED AUDIENCE", true, tags, Double.NaN, s[0], s[1], s[2], frameT);
    }

    private Sighting seeNow(int tags) {
        return see(TRUE_X, TRUE_Y, H, 180, CELL_A, CELL_Z, tags, t - 0.06);
    }

    @Test
    public void blendsASmallErrorWithTheMultiTagGain() {
        FusionCore c = still(TRUE_X + 2, TRUE_Y, 180);
        FusionCore.Decision d = c.onSighting(seeNow(2), t);
        assertEquals(FusionCore.Verdict.BLENDED, d.verdict);
        assertEquals(2.0, d.residualIn, 1e-6);
        assertEquals(-2.0 * LocalizationConfig.GAIN_MULTI_TAG, d.dx, 1e-6);
        assertEquals(TRUE_X + 2 - 0.7, c.x(), 1e-6);
        assertEquals(CELL_Z, d.heightIn, 1e-6);
        assertTrue(d.moves());
    }

    @Test
    public void oneTagUsesTheSmallGainAndTheStepIsCapped() {
        FusionCore c = still(TRUE_X, TRUE_Y + 4, 180);
        assertEquals(-4 * LocalizationConfig.GAIN_ONE_TAG, c.onSighting(seeNow(1), t).dy, 1e-6);
        FusionCore c2 = still(TRUE_X, TRUE_Y + 11, 180);
        FusionCore.Decision d = c2.onSighting(seeNow(4), t);
        assertEquals(FusionCore.Verdict.BLENDED, d.verdict);
        assertEquals(-LocalizationConfig.MAX_STEP_IN, d.dy, 1e-6);   // 0.35 x 11 = 3.85 -> 3
    }

    @Test
    public void repeatedFixesConvergeOnTheCameraPose() {
        FusionCore c = still(TRUE_X + 5, TRUE_Y - 3, 180);
        for (int i = 0; i < 40; i++) {
            for (int k = 0; k < 6; k++) {                          // the Pinpoint keeps what was written
                t += 0.02;
                c.onPinpoint(t, c.x(), c.y(), H, 0, 0, 0, true, 180, 0);
            }
            c.onSighting(seeNow(2), t);
        }
        assertEquals(TRUE_X, c.x(), 0.15);                         // stops once a step is < MIN_WRITE_IN
        assertEquals(TRUE_Y, c.y(), 0.15);
        assertTrue(c.healthy());
    }

    @Test
    public void rejectsWhenMovingOrTheFrameIsBad() {
        FusionCore c = FusionCore.standard();
        t = 1;
        c.onPinpoint(t, TRUE_X + 2, TRUE_Y, H, 60, 0, 0, true, 180, 0);
        assertRejected(c, seeNow(2), "driving");
        c.onPinpoint(t += 0.02, TRUE_X + 2, TRUE_Y, H, 0, 0, Math.toRadians(120), true, 180, 0);
        assertRejected(c, seeNow(2), "turning");
        c.onPinpoint(t += 0.02, TRUE_X + 2, TRUE_Y, H, 0, 0, 0, true, 180, 100);
        assertRejected(c, seeNow(2), "turret");
        c.onPinpoint(t += 0.02, TRUE_X + 2, TRUE_Y, H, 0, 0, Math.toRadians(60), true, 180, 50);
        assertRejected(c, seeNow(2), "camera yawing");
        c = still(TRUE_X + 2, TRUE_Y, 180);
        assertRejected(c, see(TRUE_X, TRUE_Y, H, 180, CELL_A, CELL_Z, 2, t - 0.5), "frame age");
        assertRejected(c, see(TRUE_X, TRUE_Y, H, 180, CELL_A, 40.0, 2, t - 0.06), "height");      // DOWN CELL
        assertRejected(c, new Sighting("RED AUDIENCE", true, 2, Double.NaN, Double.NaN, 40, 3, t), "NaN");
        assertRejected(c, new Sighting("RED AUDIENCE", true, 2, 5.0, 1, 40, 3, t - 0.06), "decision margin");
        assertRejected(c, new Sighting("RED AUDIENCE", true, 0, Double.NaN, 1, 40, 3, t - 0.06), "tags");
        FusionCore far = still(59.5, 136, 180);
        assertRejected(far, see(59.5, 136, Math.toRadians(90), 180, CELL_A, CELL_Z, 2, t - 0.06), "range");
        FusionCore noTurret = still(TRUE_X, TRUE_Y, Double.NaN);
        assertRejected(noTurret, seeNow(2), "turret angle unknown");
    }

    private void assertRejected(FusionCore c, Sighting s, String why) {
        double x = c.x(), y = c.y();
        FusionCore.Decision d = c.onSighting(s, t);
        assertEquals(why + ": " + d, FusionCore.Verdict.REJECTED, d.verdict);
        assertTrue(why + ": " + d, d.reason.contains(why));
        assertEquals(x, c.x(), 0);
        assertEquals(y, c.y(), 0);
    }

    @Test
    public void bigErrorIsAnOutlierUntilFourAgreeThenItSnaps() {
        FusionCore c = still(TRUE_X + 20, TRUE_Y, 180);
        for (int i = 1; i <= 3; i++) {
            FusionCore.Decision d = c.onSighting(seeNow(2), t);
            assertEquals(FusionCore.Verdict.OUTLIER, d.verdict);
            assertEquals(TRUE_X + 20, c.x(), 1e-9);
            t += 0.05;
            c.onPinpoint(t, TRUE_X + 20, TRUE_Y, H, 0, 0, 0, true, 180, 0);
        }
        FusionCore.Decision d = c.onSighting(seeNow(2), t);
        assertEquals(FusionCore.Verdict.SNAPPED, d.verdict);
        assertEquals(TRUE_X, c.x(), 1e-6);
        assertEquals(TRUE_Y, c.y(), 1e-6);
    }

    @Test
    public void outliersThatDisagreeNeverSnap() {
        FusionCore c = still(TRUE_X + 20, TRUE_Y, 180);
        for (int i = 0; i < 10; i++) {
            double wobble = (i % 2 == 0) ? 0 : 8;                   // two different "truths" 8 in apart
            FusionCore.Decision d = c.onSighting(see(TRUE_X, TRUE_Y + wobble, H, 180, CELL_A, CELL_Z, 2, t - 0.06), t);
            assertEquals(FusionCore.Verdict.OUTLIER, d.verdict);
            t += 0.05;
            c.onPinpoint(t, TRUE_X + 20, TRUE_Y, H, 0, 0, 0, true, 180, 0);
        }
    }

    @Test
    public void aCellAtTheOtherPlaceOfItsHiveIsMatchedThere() {
        // CELL names may be swapped vs the manual: a RED sighting fits whichever RED place matches the pose
        double[] cellB = FusionCore.cellPlaces(true)[1];
        double h = Math.toRadians(90);
        FusionCore c = FusionCore.standard();
        for (int i = 0; i < 25; i++) {
            t += 0.02;
            c.onPinpoint(t, 60.5, 125, h, 0, 0, 0, true, 180, 0);
        }
        FusionCore.Decision d = c.onSighting(see(59.5, 125, h, 180, cellB, CELL_Z, 2, t - 0.06), t);
        assertEquals(FusionCore.Verdict.BLENDED, d.verdict);
        assertEquals(59.5, d.measX, 1e-6);
        assertEquals(125, d.measY, 1e-6);
    }

    @Test
    public void blueCellsArePointMirroredAndNeverMatchARedPlace() {
        double[][] red = FusionCore.cellPlaces(true), blue = FusionCore.cellPlaces(false);
        assertEquals(144 - red[0][0], blue[0][0], 1e-9);
        assertEquals(144 - red[0][1], blue[0][1], 1e-9);
    }

    @Test
    public void usesThePoseAndTurretAngleOfTheFrameTime() {
        // driving +x at 20 in/s with the turret swinging 40 deg/s; the frame is 100 ms old
        FusionCore c = FusionCore.standard();
        double[] cellB = FusionCore.cellPlaces(true)[1];
        double h = Math.toRadians(90), x0 = 40, y = 125, turret0 = 200;
        for (int i = 0; i <= 25; i++) {
            t = 10 + i * 0.02;
            c.onPinpoint(t, x0 + 20 * (t - 10), y, h, 20, 0, 0, true, turret0 - 40 * (t - 10), -40);
        }
        double tf = t - 0.1;
        Sighting s = see(x0 + 20 * (tf - 10), y, h, turret0 - 40 * (tf - 10), cellB, CELL_Z, 2, tf);
        FusionCore.Decision d = c.onSighting(s, t);
        assertEquals(FusionCore.Verdict.BLENDED, d.verdict);
        assertEquals(0, d.residualIn, 1e-6);
        assertFalse(d.moves());
    }

    @Test
    public void aSecondFixRightAfterAWriteWaits() {
        FusionCore c = still(TRUE_X + 2, TRUE_Y, 180);
        assertTrue(c.onSighting(seeNow(2), t).moves());
        assertRejected(c, see(TRUE_X, TRUE_Y, H, 180, CELL_A, CELL_Z, 2, t - 0.02), "just corrected");
    }

    @Test
    public void pinpointJumpLatchesUnhealthyUntilReset() {
        FusionCore c = still(TRUE_X, TRUE_Y, 180);
        assertTrue(c.healthy());
        c.onPinpoint(t += 0.02, TRUE_X + 30, TRUE_Y, H, 0, 0, 0, true, 180, 0);
        assertFalse(c.healthy());
        assertTrue(c.healthReason().contains("JUMP"));
        c.onPinpoint(t += 0.02, TRUE_X + 30, TRUE_Y, H, 0, 0, 0, true, 180, 0);
        assertFalse(c.healthy());
        c.reset(t, TRUE_X, TRUE_Y, H);
        c.onPinpoint(t += 0.02, TRUE_X + 30, TRUE_Y, H, 0, 0, 0, true, 180, 0);   // a stale read right after
        c.onPinpoint(t += 0.02, TRUE_X, TRUE_Y, H, 0, 0, 0, true, 180, 0);
        assertTrue(c.healthy());
    }

    @Test
    public void aCameraSnapClearsAJump() {
        FusionCore c = still(TRUE_X, TRUE_Y, 180);
        c.onPinpoint(t += 0.02, TRUE_X + 25, TRUE_Y, H, 0, 0, 0, true, 180, 0);
        assertFalse(c.healthy());
        FusionCore.Decision d = null;
        for (int i = 0; i < 8 && (d == null || d.verdict != FusionCore.Verdict.SNAPPED); i++) {
            t += 0.05;                                               // the first frame straddles the jump
            c.onPinpoint(t, TRUE_X + 25, TRUE_Y, H, 0, 0, 0, true, 180, 0);
            d = c.onSighting(seeNow(2), t);
        }
        assertEquals(FusionCore.Verdict.SNAPPED, d.verdict);
        assertEquals(TRUE_X, c.x(), 1e-6);
        assertTrue(c.healthy());
    }

    @Test
    public void nanOrNotReadyPinpointIsUnhealthyAndThePoseStaysFinite() {
        FusionCore c = still(TRUE_X, TRUE_Y, 180);
        c.onPinpoint(t += 0.02, Double.NaN, TRUE_Y, H, 0, 0, 0, true, 180, 0);
        assertFalse(c.healthy());
        assertEquals(TRUE_X, c.x(), 0);
        assertEquals(FusionCore.Verdict.REJECTED, c.onSighting(seeNow(2), t).verdict);
        c.onPinpoint(t += 0.02, TRUE_X, TRUE_Y, H, 0, 0, 0, false, 180, 0);
        assertFalse(c.healthy());
        c.onPinpoint(t += 0.02, TRUE_X, TRUE_Y, H, 0, 0, 0, true, 180, 0);
        assertTrue(c.healthy());
    }

    @Test
    public void historyInterpolatesShiftsAndWrapsHeading() {
        PoseHistory ph = new PoseHistory(4);
        ph.add(1.0, 0, 0, Math.toRadians(170), 100);
        ph.add(2.0, 10, 20, Math.toRadians(-170), 120);
        PoseHistory.Sample s = ph.at(1.5);
        assertNotNull(s);
        assertEquals(5, s.x, 1e-9);
        assertEquals(10, s.y, 1e-9);
        assertEquals(Math.PI, Math.abs(s.h), 1e-9);                // across +-180, not through 0
        assertEquals(110, s.turretDeg, 1e-9);
        assertNull(ph.at(0.5));
        assertNull(ph.at(2.2));
        ph.shift(1, -1);
        assertEquals(6, ph.at(1.5).x, 1e-9);
        for (int i = 3; i <= 8; i++) {                              // ring buffer keeps the newest 4
            ph.add(i, i, 0, 0, 0);
        }
        assertNull(ph.at(4.5));
        assertEquals(7.5, ph.at(7.5).x, 1e-9);
    }

    // ---- review 1 Dec (#8) ----

    @Test
    public void invalidVelocityIsNotHealthyZeroMotion() {
        FusionCore c = still(TRUE_X, TRUE_Y, 180);
        c.onPinpoint(t += 0.02, TRUE_X, TRUE_Y, H, Double.NaN, 0, 0, true, 180, 0);
        assertFalse(c.healthy());
        assertTrue(c.healthReason().contains("velocity"));
        assertTrue(Double.isNaN(c.vx()));
        assertEquals(FusionCore.Verdict.REJECTED, c.onSighting(seeNow(2), t).verdict);
        c.onPinpoint(t += 0.02, TRUE_X, TRUE_Y, H, 0, 0, 0, true, 180, 0);
        assertTrue(c.healthy());
    }

    @Test
    public void aPoseOutsideTheFieldIsUnhealthy() {
        FusionCore c = FusionCore.standard();
        for (int i = 0; i < 5; i++) {
            c.onPinpoint(t += 0.02, 0, -20, 0, 0, 0, 0, true, 180, 0);    // e.g. a reset Pinpoint near (0, 0)
        }
        assertFalse(c.healthy());
        assertTrue(c.healthReason().contains("outside the field"));
    }

    @Test
    public void aCameraSnapNeverClearsAHeadingJump() {
        FusionCore c = still(TRUE_X, TRUE_Y, 180);
        c.onPinpoint(t += 0.02, TRUE_X + 25, TRUE_Y, H + 1.5, 0, 0, 0, true, 180, 0);   // XY and heading jump
        assertFalse(c.healthy());
        for (int i = 0; i < 10; i++) {
            t += 0.05;
            c.onPinpoint(t, TRUE_X + 25, TRUE_Y, H + 1.5, 0, 0, 0, true, 180, 0);
            c.onSighting(seeNow(2), t);
        }
        assertFalse("only a reset clears a heading jump", c.healthy());
        assertTrue(c.healthReason().contains("HEADING"));
        c.reset(t, TRUE_X, TRUE_Y, H);
        c.onPinpoint(t += 0.02, TRUE_X, TRUE_Y, H, 0, 0, 0, true, 180, 0);
        assertTrue(c.healthy());
    }

    @Test
    public void aRejectedSightingBetweenOutliersRestartsTheSnapCount() {
        FusionCore c = still(TRUE_X + 20, TRUE_Y, 180);
        for (int i = 0; i < 3; i++) {
            assertEquals(FusionCore.Verdict.OUTLIER, c.onSighting(seeNow(2), t).verdict);
            t += 0.05;
            c.onPinpoint(t, TRUE_X + 20, TRUE_Y, H, 0, 0, 0, true, 180, 0);
        }
        Sighting bad = see(TRUE_X, TRUE_Y, H, 180, CELL_A, CELL_Z, 0, t - 0.06);   // 0 tags: rejected
        assertEquals(FusionCore.Verdict.REJECTED, c.onSighting(bad, t).verdict);
        t += 0.05;
        c.onPinpoint(t, TRUE_X + 20, TRUE_Y, H, 0, 0, 0, true, 180, 0);
        assertEquals("not 4 in a row", FusionCore.Verdict.OUTLIER, c.onSighting(seeNow(2), t).verdict);
    }

    @Test
    public void theSameFrameFourTimesNeverSnaps() {
        FusionCore c = still(TRUE_X + 20, TRUE_Y, 180);
        Sighting one = seeNow(2);
        assertEquals(FusionCore.Verdict.OUTLIER, c.onSighting(one, t).verdict);
        for (int i = 0; i < 5; i++) {
            FusionCore.Decision d = c.onSighting(one, t);
            assertEquals(FusionCore.Verdict.REJECTED, d.verdict);
        }
        // a new frame continues the count (the repeats did not reset it): #2 only
        t += 0.05;
        c.onPinpoint(t, TRUE_X + 20, TRUE_Y, H, 0, 0, 0, true, 180, 0);
        assertTrue(c.onSighting(seeNow(2), t).toString().contains("#2"));
    }

    @Test
    public void motionAtCaptureTimeIsCheckedNotOnlyNow() {
        FusionCore c = still(TRUE_X, TRUE_Y, 180);
        double x = TRUE_X;
        for (int i = 0; i < 5; i++) {                                // drove at 100 in/s ...
            x += 2.0;
            c.onPinpoint(t += 0.02, x, TRUE_Y, H, 0, 0, 0, true, 180, 0);
        }
        for (int i = 0; i < 2; i++) {                                // ... and stopped 40 ms ago
            c.onPinpoint(t += 0.02, x, TRUE_Y, H, 0, 0, 0, true, 180, 0);
        }
        Sighting old = see(x - 2, TRUE_Y, H, 180, CELL_A, CELL_Z, 2, t - 0.06);
        FusionCore.Decision d = c.onSighting(old, t);
        assertEquals(FusionCore.Verdict.REJECTED, d.verdict);
        assertTrue(d.reason, d.reason.contains("at the frame"));
    }
}