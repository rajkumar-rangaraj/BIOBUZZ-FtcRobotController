package org.firstinspires.ftc.teamcode.biobuzz;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Saved alliance + SHOT SPOT, and the drive-to-spot direction. */
public class TeleOpSettingsTest {

    @Test
    public void formatParseRoundTrip() {
        TeleOpSettings s = new TeleOpSettings();
        s.alliance = HiveVision.Alliance.BLUE;
        s.spotRangeIn = 52.4;
        s.spotSpeed = 1275;
        s.spotCell = HiveVision.Cell.BLUE_REAR;
        TeleOpSettings back = TeleOpSettings.parse(s.format());
        assertEquals(HiveVision.Alliance.BLUE, back.alliance);
        assertTrue(back.hasSpot());
        assertEquals(52.4, back.spotRangeIn, 0.05);
        assertEquals(1275, back.spotSpeed, 0.5);
        assertEquals(HiveVision.Cell.BLUE_REAR, back.spotCell);
    }

    @Test
    public void ppSpotHasItsOwnKeysAndFallsBackToTheSharedSpotAsCamera() {
        TeleOpSettings s = TeleOpSettings.parse(
                "spot_range_in=36.0\nspot_speed=1440\nspot_ref=floor\nspot_cell=RED_REAR\n");
        TeleOpSettings.Spot first = s.ppSpot();             // first PP run: the shared spot, read only, as camera
        assertEquals(36.0, first.rangeIn, 0.05);
        assertEquals("camera", first.source);
        assertTrue(first.isFor(HiveVision.Cell.BLUE_AUDIENCE));
        String shared = s.format();
        s.ppSpotRangeIn = 44.2;
        s.ppSpotSpeed = 1500;
        s.ppSpotCell = HiveVision.Cell.RED_AUDIENCE;
        s.ppSpotSource = "pose";
        TeleOpSettings back = TeleOpSettings.parse(s.format());
        assertEquals("BioBuzz TeleOp's spot untouched", 36.0, back.spotRangeIn, 0.05);
        assertEquals(1440, back.spotSpeed, 0.5);
        assertEquals(HiveVision.Cell.RED_REAR, back.spotCell);
        TeleOpSettings.Spot pp = back.ppSpot();
        assertEquals(44.2, pp.rangeIn, 0.05);
        assertEquals(1500, pp.speed, 0.5);
        assertEquals(HiveVision.Cell.RED_AUDIENCE, pp.cell);
        assertEquals("pose", pp.source);
        assertTrue("only pp_ lines added", s.format().startsWith(shared.substring(0, shared.indexOf("aim_trim_deg"))));
        assertFalse(TeleOpSettings.parse("pp_spot_range_in=44\npp_spot_speed=99999\n").hasPpSpot());
    }

    @Test
    public void aSpotSavedWithoutItsCellStillHasItsSpeedButNoCell() {
        // saved before 10 Nov night: AUTO still uses the speed; TeleOp drives to it only after Share saves the CELL
        TeleOpSettings s = TeleOpSettings.parse("spot_range_in=36.0\nspot_speed=1440\nspot_ref=floor\n");
        assertTrue(s.hasSpot());
        assertEquals(null, s.spotCell);
        assertEquals(null, TeleOpSettings.parse("spot_range_in=36.0\nspot_speed=1440\nspot_ref=floor\nspot_cell=PURPLE\n")
                .spotCell);
        assertEquals(null, TeleOpSettings.parse("spot_range_in=abc\nspot_speed=1440\nspot_ref=floor\nspot_cell=RED_REAR\n")
                .spotCell);                                            // no valid spot: no CELL either
        assertFalse(s.spotIsFor(HiveVision.Cell.BLUE_REAR));
    }

    @Test
    public void theSpotFollowsItsCellAndTheSameCellOnTheOtherAlliance() {
        TeleOpSettings s = TeleOpSettings.parse("spot_range_in=36.0\nspot_speed=1440\nspot_ref=floor\nspot_cell=BLUE_REAR\n");
        assertTrue(s.spotIsFor(HiveVision.Cell.BLUE_REAR));
        assertFalse(s.spotIsFor(HiveVision.Cell.BLUE_AUDIENCE));      // the other CELL of the same HIVE (6 Nov: 35 in further)
        assertTrue(s.spotIsFor(HiveVision.Cell.RED_AUDIENCE));        // point-symmetric twin: also starts upward
        assertFalse(s.spotIsFor(HiveVision.Cell.RED_REAR));
        assertFalse(s.spotIsFor(null));
        for (HiveVision.Cell c : HiveVision.Cell.values()) {
            assertEquals(c, c.otherAlliance().otherAlliance());
            assertTrue(c.belongsTo(HiveVision.Alliance.RED) != c.otherAlliance().belongsTo(HiveVision.Alliance.RED));
        }
        assertEquals(HiveVision.startingUpCell(HiveVision.Alliance.BLUE),
                HiveVision.startingUpCell(HiveVision.Alliance.RED).otherAlliance());
    }

    @Test
    public void allianceOnlyAndBadFiles() {
        TeleOpSettings s = TeleOpSettings.parse("alliance=BLUE\n");
        assertEquals(HiveVision.Alliance.BLUE, s.alliance);
        assertFalse(s.hasSpot());
        assertEquals(HiveVision.Alliance.RED, TeleOpSettings.parse("").alliance);
        assertEquals(HiveVision.Alliance.RED, TeleOpSettings.parse("alliance=GREEN").alliance);
        assertFalse(TeleOpSettings.parse("spot_range_in=abc\nspot_speed=1250").hasSpot());
        assertFalse(TeleOpSettings.parse("spot_range_in=50\nspot_speed=99999").hasSpot());
    }

    @Test
    public void spotForwardDrivesTowardTheSavedDistance() {
        // camera + launcher are on the back: too far from the HIVE -> drive backward (negative forward)
        assertTrue(MotionController.spotForward(70, 50) < 0);
        assertTrue(MotionController.spotForward(30, 50) > 0);
        assertEquals(0, MotionController.spotForward(50.8, 50), 0);
        assertEquals(-BioBuzzConstants.SPOT_MAX_POWER, MotionController.spotForward(200, 50), 1e-9);
        assertEquals(BioBuzzConstants.SPOT_MIN_POWER, MotionController.spotForward(48, 50), 1e-9);
    }

    @Test
    public void tuneValuesRoundTripAndBadValuesFallBack() {
        TeleOpSettings s = new TeleOpSettings();
        s.aimTrimDeg = -2.5;
        s.feedPower = 0.45;
        s.feedPauseSec = 0.7;
        s.feedEmptyWaitSec = 0.05;
        TeleOpSettings back = TeleOpSettings.parse(s.format());
        assertEquals(-2.5, back.aimTrimDeg, 1e-9);
        assertEquals(0.45, back.feedPower, 1e-9);
        assertEquals(0.7, back.feedPauseSec, 1e-9);
        assertEquals(0.05, back.feedEmptyWaitSec, 1e-9);
        TeleOpSettings bad = TeleOpSettings.parse("aim_trim_deg=45\nfeed_power=2\nfeed_pause_sec=-1\nfeed_empty_wait_sec=0\n");
        assertEquals(0, bad.aimTrimDeg, 0);
        assertEquals(BioBuzzConstants.INDEXER_FEED_POWER, bad.feedPower, 0);
        assertEquals(BioBuzzConstants.SHOT_MIN_INTERVAL_SEC, bad.feedPauseSec, 0);
        assertEquals(BioBuzzConstants.SHOT_EMPTY_WAIT_SEC, bad.feedEmptyWaitSec, 0);
        assertEquals("a file saved before the empty wait existed gets the default", BioBuzzConstants.SHOT_EMPTY_WAIT_SEC,
                TeleOpSettings.parse("feed_power=0.40\nfeed_pause_sec=0.25\n").feedEmptyWaitSec, 0);
    }

    @Test
    public void spotSavedBeforeFloorDistanceIsDropped() {
        // 31 Oct saves measured to the visible-tag average; 1-4 Nov saves to the SDK range with the old hood's speeds:
        // both must be saved again
        assertFalse(TeleOpSettings.parse("alliance=BLUE\nspot_range_in=55.6\nspot_speed=1250\n").hasSpot());
        assertFalse(TeleOpSettings.parse("spot_range_in=55.6\nspot_speed=1250\nspot_ref=cluster\n").hasSpot());
        assertTrue(TeleOpSettings.parse("spot_range_in=36.0\nspot_speed=1150\nspot_ref=floor\n").hasSpot());
    }

    @Test
    public void autoPositionTaughtWithTheOldHoodIsDroppedToo() {
        String old = "spot_range_in=55.6\nspot_speed=1250\nspot_ref=cluster\n"
                + "shoot_fwd_in=-31.5\nshoot_left_in=-8\nshoot_heading_deg=-42\naim_trim_deg=1.5\n";
        TeleOpSettings s = TeleOpSettings.parse(old);
        assertFalse(s.hasSpot());
        assertFalse(s.hasShootPose());
        assertEquals(1.5, s.aimTrimDeg, 1e-9);                                       // the trim is kept
        // a new-era file keeps the taught position even without a spot
        TeleOpSettings n = new TeleOpSettings();
        n.shootFwdIn = -30;
        n.shootLeftIn = -5;
        n.shootHeadingDeg = -40;
        assertTrue(TeleOpSettings.parse(n.format()).hasShootPose());
        // 12 Dec night: a position taught from the old OLD AUTO start (intake against the wall, no shoot_start) is dropped
        assertFalse(TeleOpSettings.parse("spot_ref=floor\nshoot_fwd_in=-31.5\nshoot_left_in=-8\nshoot_heading_deg=-42\n")
                .hasShootPose());
    }

    @Test
    public void holdTurnTurnsBackToTheAimedHeading() {
        assertEquals(0, MotionController.holdTurnCw(-35, -35.5), 0);                 // inside the dead band
        assertTrue(MotionController.holdTurnCw(-35, -30) > 0);                        // drifted CCW -> turn clockwise
        assertTrue(MotionController.holdTurnCw(-35, -40) < 0);
        assertTrue(Math.abs(MotionController.holdTurnCw(-35, -37)) >= BioBuzzConstants.TURN_MIN_POWER);
        assertTrue(Math.abs(MotionController.holdTurnCw(0, 90)) <= BioBuzzConstants.HOLD_MAX_TURN);
    }

    @Test
    public void positiveAimTrimTurnsTheRobotLeft() {
        // CELL dead ahead of the camera, trim +2: aiming must turn counter-clockwise (left), so the shots go left
        HiveVision.Target t = new HiveVision.Target(HiveVision.Cell.BLUE_REAR, 4, 0, 2, 55, 0, 0, 55, 0);
        assertEquals(2, t.bearingDeg, 1e-9);
        assertTrue(HiveVision.aimTurnCw(t.bearingDeg) < 0);
    }

    @Test
    public void taughtAutoPositionRoundTripsAndIsOptional() {
        assertFalse(new TeleOpSettings().hasShootPose());
        TeleOpSettings s = new TeleOpSettings();
        s.shootFwdIn = -31.5;
        s.shootLeftIn = -8;
        s.shootHeadingDeg = -42;
        TeleOpSettings back = TeleOpSettings.parse(s.format());
        assertTrue(back.hasShootPose());
        assertEquals(-31.5, back.shootFwdIn, 0.05);
        assertEquals(-8, back.shootLeftIn, 0.05);
        assertEquals(-42, back.shootHeadingDeg, 0.05);
        assertFalse(TeleOpSettings.parse("shoot_fwd_in=-500\nshoot_left_in=0\nshoot_heading_deg=0\n").hasShootPose());
    }
}