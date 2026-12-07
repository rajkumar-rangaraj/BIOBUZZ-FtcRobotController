package org.firstinspires.ftc.teamcode.lr1.tour;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.fieldtour.FieldMap;
import org.junit.Test;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

public class TourPlanTest {
    @Test
    public void wholeRouteIsClearOfWallsHiveLegsAndFlowers() {
        List<TourPlan.Stop> plan = TourPlan.plan();
        for (TourPlan.Stop s : plan) {
            System.out.println(s);
        }
        assertNull(TourPlan.pathProblem(plan));
    }

    @Test
    public void visitsEveryTileOnceAndStaysOnThatTile() {
        Set<String> seen = new HashSet<>();
        double half = FieldMap.TILE_IN / 2;
        for (TourPlan.Stop s : TourPlan.plan()) {
            if (!s.tile) {
                continue;
            }
            assertTrue("twice: " + s, seen.add(s.label));
            int c = Integer.parseInt(s.label.substring(6, 7)), r = Integer.parseInt(s.label.substring(9, 10));
            assertTrue(s + " on its tile x", Math.abs(s.x - FieldMap.tileCentreX(c)) < half);
            assertTrue(s + " on its tile y", Math.abs(s.y - FieldMap.tileCentreY(r)) < half);
        }
        assertEquals(36, seen.size());
    }

    @Test
    public void goesUnderTheHiveBetweenItsLegs() {
        int under = 0;
        for (TourPlan.Stop s : TourPlan.plan()) {
            if (s.tile && Math.abs(s.x) < FieldMap.HIVE_FRAME_HALF_X_IN && Math.abs(s.y) < FieldMap.HIVE_FRAME_HALF_Y_IN) {
                under++;
            }
        }
        assertEquals(4, under);
    }

    @Test
    public void everyMoveIsStraightForwardBackOrSidewaysAndMostAreForward() {
        double px = TourPlan.startX(), py = TourPlan.startY(), sidewaysIn = 0;
        int sideways = 0, forward = 0;
        for (TourPlan.Stop s : TourPlan.plan()) {
            double dx = s.x - px, dy = s.y - py;
            assertTrue("diagonal move to " + s, Math.abs(dx) < 1e-9 || Math.abs(dy) < 1e-9);
            if (Math.abs(dy) > 1e-9) {
                sideways++;
                sidewaysIn += Math.abs(dy);
            } else if (Math.abs(dx) > 1e-9) {
                forward++;
            }
            px = s.x;
            py = s.y;
        }
        // the column-by-column tour had 37 sideways moves (~820 in)
        assertTrue("sideways moves: " + sideways, sideways <= 14);
        assertTrue("sideways inches: " + sidewaysIn, sidewaysIn < 400);
        assertTrue("forward moves: " + forward, forward > sideways);
    }

    @Test
    public void offTheStopAfterAShortLegGoesBackOntoTheRouteBeforeUnderTheHive() {
        // review 7 Dec: SHORT near C4 R5 (planned ~(11.35, 35.25)), measured (14.325, 34.869); the straight line to
        // C4 R4 puts the front at x ~23.25 while the side is inside |y| < 19.5 - into the HIVE leg band
        List<TourPlan.Stop> plan = TourPlan.plan();
        int i = 0;
        while (!plan.get(i).label.equals("tile C4 R4")) {
            i++;
        }
        TourPlan.Stop prev = plan.get(i - 1);
        assertEquals("tile C4 R5", prev.label);
        double x = 14.325, y = 34.869;
        assertNotNull(TourPlan.segmentProblem(x, y, plan.get(i).x, plan.get(i).y, true));
        TourPlan.Move m = TourPlan.nextMove(plan, i, x, y);
        assertNull(m.blocked);
        assertTrue(m.recovery);
        assertSame(prev, m.target);
        TourPlan.Move again = TourPlan.nextMove(plan, i, prev.x, prev.y);
        assertFalse(again.recovery);
        assertSame(plan.get(i), again.target);
    }

    @Test
    public void noSafeMoveIsBlockedNotDriven() {
        List<TourPlan.Stop> plan = TourPlan.plan();
        int i = 0;
        while (!plan.get(i).label.equals("tile C4 R4")) {
            i++;
        }
        TourPlan.Move m = TourPlan.nextMove(plan, i, 14.3, 15.0);   // the front already in the HIVE leg band
        assertNotNull(m.blocked);
        assertNull(m.target);
    }

    @Test
    public void fromEveryPlannedStopTheNextMoveIsTheStraightPlannedLeg() {
        List<TourPlan.Stop> plan = TourPlan.plan();
        double px = TourPlan.startX(), py = TourPlan.startY();
        for (int i = 0; i < plan.size(); i++) {
            TourPlan.Move m = TourPlan.nextMove(plan, i, px, py);
            assertFalse(plan.get(i).toString(), m.recovery);
            assertSame(plan.get(i), m.target);
            px = plan.get(i).x;
            py = plan.get(i).y;
        }
    }

    @Test
    public void startsAndEndsAtTheMiddleOfOurWall() {
        List<TourPlan.Stop> plan = TourPlan.plan();
        TourPlan.Stop home = plan.get(plan.size() - 1);
        assertEquals(TourPlan.startX() + TourPlan.HOME_GAP_IN, home.x, 1e-9);
        assertEquals(0.0, home.y, 1e-9);
        assertEquals(-FieldMap.FIELD_HALF_IN, TourPlan.startX() - TourPlan.REAR_IN, 1e-9);
        assertEquals(0.0, plan.get(0).y, 1e-9);
    }
}
