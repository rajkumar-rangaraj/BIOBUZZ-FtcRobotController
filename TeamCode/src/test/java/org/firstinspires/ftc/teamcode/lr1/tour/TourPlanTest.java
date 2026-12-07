package org.firstinspires.ftc.teamcode.lr1.tour;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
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
        TourPlan.Move m = TourPlan.nextMove(plan, i, x, y, 0);
        assertEquals(TourPlan.Kind.BACK, m.kind);
        assertSame(prev, m.target);
        TourPlan.Move again = TourPlan.nextMove(plan, i, prev.x, prev.y, 0);
        assertEquals(TourPlan.Kind.GO, again.kind);
        assertSame(plan.get(i), again.target);
    }

    @Test
    public void noSafeMoveIsBlockedNotDriven() {
        List<TourPlan.Stop> plan = TourPlan.plan();
        int i = 0;
        while (!plan.get(i).label.equals("tile C4 R4")) {
            i++;
        }
        TourPlan.Move m = TourPlan.nextMove(plan, i, 14.3, 15.0, 0);   // the front already in the HIVE leg band
        assertEquals(TourPlan.Kind.BLOCKED, m.kind);
        assertNotNull(m.blocked);
        assertNull(m.target);
    }

    @Test
    public void fromEveryPlannedStopTheNextMoveIsTheStraightPlannedLeg() {
        List<TourPlan.Stop> plan = TourPlan.plan();
        double px = TourPlan.startX(), py = TourPlan.startY();
        for (int i = 0; i < plan.size(); i++) {
            TourPlan.Move m = TourPlan.nextMove(plan, i, px, py, 0);
            assertEquals(plan.get(i).toString(), TourPlan.Kind.GO, m.kind);
            assertSame(plan.get(i), m.target);
            px = plan.get(i).x;
            py = plan.get(i).y;
        }
    }

    private static int index(List<TourPlan.Stop> plan, String label) {
        for (int i = 0; i < plan.size(); i++) {
            if (plan.get(i).label.equals(label)) {
                return i;
            }
        }
        throw new AssertionError(label);
    }

    @Test
    public void theTurnWhileDrivingIsCheckedWithTheRotatedFootprint() {
        // review round 2: resume toward C4 R2 from (11.35, 0) facing 90 deg; the follower turns 90 -> 0 along the
        // line, and at 40 % a chassis corner is at about (23.71, -10.89) - inside the HIVE leg band
        List<TourPlan.Stop> plan = TourPlan.plan();
        int i = index(plan, "tile C4 R2");
        TourPlan.Stop s = plan.get(i);
        double h = Math.PI / 2, x = 11.35, y = 0;
        assertNull("clear at heading 0", TourPlan.segmentProblem(x, y, s.x, s.y, true));
        double t = 0.4;
        assertEquals("HIVE leg", TourPlan.problem(x + (s.x - x) * t, y + (s.y - y) * t, h * (1 - t), true));
        assertNotNull(TourPlan.sweptProblem(x, y, h, s.x, s.y, 0, true));
        TourPlan.Move m = TourPlan.nextMove(plan, i, x, y, h);
        assertNotEquals(TourPlan.Kind.GO, m.kind);
        if (m.target != null) {
            assertNull(TourPlan.sweptProblem(x, y, h, m.target.x, m.target.y, 0, true));
        }
    }

    @Test
    public void turnsInPlaceFirstWhenOnlyTheTurnOnTheWayIsInTheWay() {
        List<TourPlan.Stop> plan = TourPlan.plan();
        int i = index(plan, "tile C4 R4");
        TourPlan.Stop prev = plan.get(i - 1);                           // C4 R5, the way in under the HIVE
        double h = Math.toRadians(60);
        assertNotNull(TourPlan.sweptProblem(prev.x, prev.y, h, plan.get(i).x, plan.get(i).y, 0, true));
        assertEquals(TourPlan.Kind.TURN, TourPlan.nextMove(plan, i, prev.x, prev.y, h).kind);
        assertEquals(TourPlan.Kind.GO, TourPlan.nextMove(plan, i, prev.x, prev.y, Math.toRadians(1)).kind);
        assertEquals(TourPlan.Kind.GO, TourPlan.nextMove(plan, i, prev.x, prev.y, 2 * Math.PI - 0.01).kind);
    }

    @Test
    public void aHeadingThatIsNotANumberIsBlocked() {
        List<TourPlan.Stop> plan = TourPlan.plan();
        assertEquals(TourPlan.Kind.BLOCKED, TourPlan.nextMove(plan, 3, plan.get(2).x, plan.get(2).y, Double.NaN).kind);
    }

    @Test
    public void theRotatedFootprintAtNinetyDegreesSwapsLengthAndWidth() {
        // C4 R4 under the HIVE (x 11.4): facing 0 the front reaches x 21.26; facing 90 deg it reaches only 19.5
        double x = 13.0, y = 11.75;
        assertEquals("HIVE leg", TourPlan.problem(x, y, true));
        assertNull(TourPlan.problem(x, y, Math.PI / 2, true));
    }

    @Test
    public void homeAndDepartureLegsStillCheckThePhysicalWall() {
        // review round 3: resuming HOME from (-61.51, 10) at 90 deg - at 45 deg a rear corner reaches x ~ -72.89,
        // past our alliance wall at -70.5; only the 2 in gap is dropped for these legs, never the wall itself
        List<TourPlan.Stop> plan = TourPlan.plan();
        int last = plan.size() - 1;
        TourPlan.Stop home = plan.get(last);
        assertEquals("HOME", home.label);
        double x = -61.51, y = 10, h = Math.PI / 2;
        assertEquals("into our alliance wall", TourPlan.problem(x, y - 5, Math.PI / 4, false));
        assertNotNull(TourPlan.moveProblem(x, y, h, home.x, home.y, TourPlan.wallsChecked(last, plan.size())));
        assertNotEquals(TourPlan.Kind.GO, TourPlan.nextMove(plan, last, x, y, h).kind);
        assertNull(TourPlan.problem(TourPlan.startX(), 0, false));               // the start: back on the wall
        assertNotNull(TourPlan.problem(TourPlan.startX() - 0.1, 0, false));
        assertNotNull(TourPlan.problem(0, -TourPlan.WALL + TourPlan.HALF_W_IN + 1, false));   // other walls: 2 in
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
