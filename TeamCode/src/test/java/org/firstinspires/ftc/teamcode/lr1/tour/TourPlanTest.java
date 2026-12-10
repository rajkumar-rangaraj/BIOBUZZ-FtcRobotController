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
            assertTrue("diagonal move to " + s, Math.min(Math.abs(dx), Math.abs(dy)) <= TourPlan.SMALL_JOG_IN + 1e-9);
            if (Math.abs(dy) > Math.abs(dx)) {
                sideways++;
                sidewaysIn += Math.abs(dy);
            } else if (Math.abs(dx) > 1e-9) {
                forward++;
            }
            px = s.x;
            py = s.y;
        }
        // 9 Dec: centre-to-centre moves (coach) cost short sideways line-ups beside the FLOWERs and the detours round
        // them; still mostly forward, and far fewer sideways inches than the old column-by-column tour (~820 in)
        assertTrue("sideways moves: " + sideways, sideways <= 26);
        assertTrue("sideways inches: " + sidewaysIn, sidewaysIn < 520);
        assertTrue("forward moves: " + forward, forward > sideways);
    }

    @Test
    public void everyTileStopIsTheMiddleOfTheTileAndOnlyTilesBesideAFlowerAreShifted() {
        // 9 Dec coach: "push to the middle of that block, then move; in all blocks move through the middle"
        int flowerShifts = 0, hiveShifts = 0;
        for (TourPlan.Stop s : TourPlan.plan()) {
            if (!s.tile) {
                continue;
            }
            int c = Integer.parseInt(s.label.substring(6, 7)), r = Integer.parseInt(s.label.substring(9, 10));
            double dx = s.x + TourPlan.BODY_AHEAD_IN - FieldMap.tileCentreX(c), dy = s.y - FieldMap.tileCentreY(r);
            assertTrue(s + " shifted on both axes", Math.abs(dx) < 1e-9 || Math.abs(dy) < 1e-9);
            double off = Math.hypot(dx, dy);
            if (off < 1e-9) {
                continue;
            }
            boolean besideFlower = false;
            for (FieldMap.Place p : FieldMap.Place.values()) {
                if (p.name().startsWith("FLOWER")
                        && Math.hypot(p.x - FieldMap.tileCentreX(c), p.y - FieldMap.tileCentreY(r)) < FieldMap.TILE_IN * 0.8) {
                    besideFlower = true;
                }
            }
            if (besideFlower) {
                flowerShifts++;
                assertTrue(s + " off the middle by " + off, off <= 2.5);
                continue;
            }
            // the only other shifts: columns 2 and 5 nudged 0.45 in AWAY from the HIVE end leg (rows 3-4 need it; the
            // whole column moves so the moves along it stay straight)
            assertTrue(s + " shifted but not beside a FLOWER or a HIVE leg", c == 2 || c == 5);
            assertEquals(s + " shift", 0.45, off, 0.06);
            assertEquals(s + " away from the leg", c == 2 ? -1.0 : 1.0, Math.signum(dx), 0);
            hiveShifts++;
        }
        assertEquals(8, flowerShifts);
        assertEquals(10, hiveShifts);
    }

    @Test
    public void noShortMovesExceptLeavingTheWallAndHome() {
        // Opus review 9 Dec: Pedro on LR1 can't finish a 1.5 - 2.5 in move reliably - every other move is >= 6 in
        List<TourPlan.Stop> plan = TourPlan.plan();
        for (int i = 1; i < plan.size() - 1; i++) {
            double len = TourPlan.plannedLegIn(plan, i);
            assertTrue(plan.get(i) + " is a short move: " + len + " in", len >= 6.0);
        }
    }

    @Test
    public void aStopCountsOnlyWhenTheNextMoveIsClearFromWhereTheRobotReallyIs() {
        // GPT review 9 Dec: too close to the wall to slide sideways is not "reached" (real-pose checks keep >= 1 in)
        List<TourPlan.Stop> plan = TourPlan.plan();
        TourPlan.Stop off = plan.get(0);
        assertFalse(TourPlan.readyFor(plan, 1, TourPlan.startX() + 0.5, 0, 0));
        assertTrue(TourPlan.readyFor(plan, 1, off.x, off.y, 0));
        // GPT round 4: a clear turn first does not hide a blocked move after it (HIVE leg in the way of C4 R4)
        int i = index(plan, "tile C4 R4");
        assertFalse(TourPlan.readyFor(plan, i, 13.20, 35.25, Math.toRadians(5)));
        assertFalse(TourPlan.readyFor(plan, i, 13.20, 35.25, 0));
    }

    @Test
    public void aNormalStoppingErrorNextToTheHiveLegDoesNotBlockTheTour() {
        // 9 Dec field run (tour_20261209_155016): ARRIVED at C2 R4 0.08 in off, (-36.5961, 11.6862) at 359.85 deg -
        // 0.08 in inside the planned 2 in HIVE-leg gap, and every move from there was refused (BLOCKED)
        List<TourPlan.Stop> plan = TourPlan.plan();
        int i = index(plan, "tile C2 R4");
        double x = -36.5961, y = 11.6862, h = Math.toRadians(359.8469);
        assertTrue(TourPlan.readyFor(plan, i + 1, x, y, h));
        assertEquals(TourPlan.Kind.GO, TourPlan.nextMove(plan, i + 1, x, y, h).kind);
        // still never closer than 1 in to the leg: 1.2 in further toward it is refused
        assertFalse(TourPlan.readyFor(plan, i + 1, x + 1.2, y, h));
        // the plan itself still keeps the full 2 in gap everywhere
        assertNull(TourPlan.pathProblem(plan));
    }

    @Test
    public void smallStoppingErrorsAtAnyStopNeverBlockTheNextMove() {
        // the 2 in plan gaps minus the 1 in real-pose slack: +-0.75 in / +-1 deg at EVERY stop must still be "ready"
        List<TourPlan.Stop> plan = TourPlan.plan();
        double[] d = {-0.75, 0, 0.75}, hd = {-1, 0, 1};
        for (int i = 0; i < plan.size() - 1; i++) {
            TourPlan.Stop s = plan.get(i);
            for (double dx : d) {
                for (double dy : d) {
                    for (double hh : hd) {
                        double h = Math.toRadians(hh < 0 ? 360 + hh : hh);
                        if (i == 0 && dx < 0) {
                            continue;                           // off the wall: short = back toward the wall
                        }
                        assertTrue(s + " + (" + dx + ", " + dy + ", " + hh + " deg) not ready for " + plan.get(i + 1),
                                TourPlan.readyFor(plan, i + 1, s.x + dx, s.y + dy, h));
                    }
                }
            }
        }
    }

    @Test
    public void aLegCountsAsReachedOnlyCloseToItsStopOtherwiseAgainThenStuck() {
        // reviews 9 Dec: half the leg, >= 0.75 in, <= the 3 in SHORT window (a full tile leg keeps 3 in)
        assertEquals(3.0, LegWatch.arriveTolIn(23.5, 0.75, 3.0), 1e-9);
        assertEquals(0.825, LegWatch.arriveTolIn(1.65, 0.75, 3.0), 1e-9);
        assertEquals(0.75, LegWatch.arriveTolIn(1.0, 0.75, 3.0), 1e-9);
        assertEquals(LegWatch.Arrival.ACCEPT, LegWatch.judge(2.9, 3.0, 0, 2));
        assertEquals(LegWatch.Arrival.RETRY, LegWatch.judge(1.65, 0.825, 0, 2));
        assertEquals(LegWatch.Arrival.RETRY, LegWatch.judge(1.65, 0.825, 1, 2));
        assertEquals(LegWatch.Arrival.GIVE_UP, LegWatch.judge(1.65, 0.825, 2, 2));
        // GPT review: with NO movement, no planned stop may count as reached (every line-up / HOME is really driven)
        java.util.List<TourPlan.Stop> plan = TourPlan.plan();
        for (int i = 0; i < plan.size(); i++) {
            double len = TourPlan.plannedLegIn(plan, i);
            double tol = LegWatch.arriveTolIn(len, LR1FieldTour.ARRIVE_MIN_IN, LR1FieldTour.NEAR_END_IN);
            assertNotEquals(plan.get(i) + " (leg " + len + " in) skipped without moving",
                    LegWatch.Arrival.ACCEPT, LegWatch.judge(len, tol, 0, LR1FieldTour.LEG_RETRIES));
        }
    }

    @Test
    public void theStartGoesStraightOutToTheMiddleOfTheStartTileFirst() {
        // 9 Dec: the start is CENTRED on tile C1 R4 (not on the R3/R4 seam) - the first move is straight forward only
        List<TourPlan.Stop> plan = TourPlan.plan();
        TourPlan.Stop first = plan.get(0);
        assertEquals("tile C1 R4", first.label);
        assertEquals(FieldMap.tileCentreX(1), first.x + TourPlan.BODY_AHEAD_IN, 1e-9);
        assertEquals(FieldMap.tileCentreY(4), first.y, 1e-9);
        assertEquals("forward only, off the wall", TourPlan.startY(), first.y, 1e-9);
    }

    @Test
    public void neverDrivesAlongTheWallPastAFlowerOrAcrossAHiveLeg() {
        // the straight centre-to-centre move is blocked there, so the plan goes round through the neighbouring tiles
        assertNull(TourPlan.legs(TourPlan.tileStop(1, 3), TourPlan.tileStop(1, 2)));
        assertNull(TourPlan.legs(TourPlan.tileStop(6, 4), TourPlan.tileStop(6, 5)));
        assertNull(TourPlan.legs(TourPlan.tileStop(4, 1), TourPlan.tileStop(5, 1)));
        assertNull(TourPlan.legs(TourPlan.tileStop(2, 6), TourPlan.tileStop(3, 6)));
        assertNull(TourPlan.legs(TourPlan.tileStop(2, 3), TourPlan.tileStop(3, 3)));
        assertTrue(TourPlan.tilePath(new int[]{1, 3}, new int[]{1, 2}).size() > 2);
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
        assertEquals(FieldMap.tileCentreY(4), home.y, 1e-9);                 // back where it started (C1 R4 centre)
        assertEquals(-FieldMap.FIELD_HALF_IN, TourPlan.startX() - TourPlan.REAR_IN, 1e-9);
        assertEquals(TourPlan.startY(), plan.get(0).y, 1e-9);
    }
}
