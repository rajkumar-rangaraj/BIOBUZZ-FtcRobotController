package org.firstinspires.ftc.teamcode.lr1.tour;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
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
    public void startsAndEndsAtTheMiddleOfOurWall() {
        List<TourPlan.Stop> plan = TourPlan.plan();
        TourPlan.Stop home = plan.get(plan.size() - 1);
        assertEquals(TourPlan.startX() + TourPlan.HOME_GAP_IN, home.x, 1e-9);
        assertEquals(0.0, home.y, 1e-9);
        assertEquals(-FieldMap.FIELD_HALF_IN, TourPlan.startX() - TourPlan.REAR_IN, 1e-9);
        assertEquals(0.0, plan.get(0).y, 1e-9);
    }
}
