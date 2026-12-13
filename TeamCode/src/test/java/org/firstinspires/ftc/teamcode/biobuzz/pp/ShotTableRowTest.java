package org.firstinspires.ftc.teamcode.biobuzz.pp;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.biobuzz.ShotResults;
import org.junit.Test;

public class ShotTableRowTest {

    @Test
    public void lbDpadMapsUpLongDownShortLeftSideRightIn() {
        assertEquals(ShotResults.Result.LONG, ShotTableRow.labelFor(true, false, false, false));
        assertEquals(ShotResults.Result.SHORT, ShotTableRow.labelFor(false, true, false, false));
        assertEquals(ShotResults.Result.SIDE, ShotTableRow.labelFor(false, false, true, false));
        assertEquals(ShotResults.Result.IN, ShotTableRow.labelFor(false, false, false, true));
        assertNull(ShotTableRow.labelFor(false, false, false, false));
    }

    @Test
    public void speedStepsAreClamped() {
        assertEquals(1425, ShotTableRow.adjustSpeed(1400, 25), 0);
        assertEquals(ShotTableRow.MIN_SPEED, ShotTableRow.adjustSpeed(1005, -10), 0);
        assertEquals(ShotTableRow.MAX_SPEED, ShotTableRow.adjustSpeed(ShotTableRow.MAX_SPEED - 5, 25), 0);
    }

    @Test
    public void anEmptyRowCannotBeSavedAndClearStartsAgain() {
        ShotTableRow row = new ShotTableRow();
        assertNotNull(row.refuseReason());
        row.label(ShotResults.Result.IN, 1430);
        assertNull(row.refuseReason());
        row.clear();
        assertEquals(0, row.total());
        assertNotNull(row.refuseReason());
    }

    @Test
    public void csvLineHasTheHeaderColumnsAndAveragesTheLaunchSpeeds() {
        ShotTableRow row = new ShotTableRow();
        row.ballLaunched(1420, 1430);
        row.ballLaunched(1440, 1430);
        row.ballLaunched(Double.NEGATIVE_INFINITY, 1430);              // no reading: not averaged
        row.label(ShotResults.Result.IN, 1430);
        row.label(ShotResults.Result.IN, 1430);
        row.label(ShotResults.Result.SHORT, 1430);
        assertFalse(row.mixedSpeed());
        String line = row.csvLine("2026-12-12 18:00:00", "BLUE", 38.94, 38.4, 3, "BLUE_REAR", 1430,
                row.actualAvg(1400), 12.612, 1400);
        assertEquals("2026-12-12 18:00:00,BLUE,38.9,38.4,0.5,3,BLUE_REAR,1430,1430,12.61,2,1,0,0,1400", line);
        assertEquals(ShotTableRow.HEADER.split(",").length, line.split(",", -1).length);
    }

    @Test
    public void missingCameraLeavesEmptyColumnsAndWarns() {
        ShotTableRow row = new ShotTableRow();
        row.label(ShotResults.Result.LONG, 1500);
        String line = row.csvLine("t", "RED", 50, Double.NaN, 0, null, 1500, row.actualAvg(1495), 12.5, 1540);
        assertEquals("t,RED,50.0,,,0,,1500,1495,12.50,0,0,1,0,1540", line);
        assertEquals("no camera", ShotTableRow.distanceWarning(50, Double.NaN));
        assertNotNull(ShotTableRow.distanceWarning(50, 46.5));
        assertNull(ShotTableRow.distanceWarning(50, 47.5));
    }

    @Test
    public void aSpeedChangeMidRowIsFlaggedAndCannotBeSaved() {
        ShotTableRow row = new ShotTableRow();
        row.label(ShotResults.Result.IN, 1400);
        assertEquals("the row's speed is latched at its first label", 1400, row.rowTarget(), 0);
        row.label(ShotResults.Result.IN, 1425);
        assertTrue(row.mixedSpeed());
        assertEquals(1400, row.rowTarget(), 0);
        assertNotNull(row.refuseReason());
        row.clear();
        assertFalse(row.mixedSpeed());
        assertTrue(Double.isNaN(row.rowTarget()));
    }
}
