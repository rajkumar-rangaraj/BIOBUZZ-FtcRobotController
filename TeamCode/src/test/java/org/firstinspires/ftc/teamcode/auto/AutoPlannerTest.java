package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.AutoField.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.fieldtour.FieldMap;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

public class AutoPlannerTest {

    private static final double FIRE_SEC = 8.0;     // aim + settle + 4 pockets, slow case

    @Test
    public void startsAreLegal() {
        for (Start s : Start.values()) {
            Pose p = start(s);
            assertNull(s.name(), AutoPlanner.footprintProblem(p, null));
            double[][] c = AutoPlanner.corners(p);
            boolean touching = false;
            for (double[] k : c) {
                touching |= Math.abs(Math.abs(k[0]) - WALL_IN) < 0.01 || Math.abs(Math.abs(k[1]) - WALL_IN) < 0.01;
                assertTrue(s + " in the LOADING ZONE", !(k[0] < ZONE_INNER_X && k[1] > ZONE_Y_MIN && k[1] < ZONE_Y_MAX));
            }
            assertTrue(s + " must touch the wall (G304.C)", touching);
        }
    }

    @Test
    public void slotsArePartlyInTheZoneOffTheWallAndApart() {
        for (Slot s : Slot.values()) {
            Pose p = slot(s);
            assertNull(AutoPlanner.footprintProblem(p, s.other()));
            double robotYMin = p.y - HALF_WIDTH_IN, robotYMax = p.y + HALF_WIDTH_IN;
            double inside = Math.min(robotYMax, ZONE_Y_MAX) - Math.max(robotYMin, ZONE_Y_MIN);
            assertEquals(PARK_IN_ZONE_IN, inside, 1e-9);
            assertTrue("intake must be off the wall for LEAVE", p.x - HALF_LENGTH_IN > -WALL_IN + 1.5);
            assertTrue("robot must reach into the zone", p.x - HALF_LENGTH_IN < ZONE_INNER_X);
        }
        double gap = (SLOT_A_Y - HALF_WIDTH_IN) - (SLOT_B_Y + HALF_WIDTH_IN);
        assertTrue("gap between the two parked robots: " + gap, gap >= 8);
    }

    @Test
    public void shotIsStraightOnAndOnOurSide() {
        assertEquals(CELL_X, SHOT.x, 1e-9);
        assertEquals(FACE_AUDIENCE, SHOT.headingDeg, 1e-9);
        assertNull(AutoPlanner.footprintProblem(SHOT, null));
    }

    @Test
    public void gardenSweepReachesEveryPollen() {
        Pose end = AutoPlanner.end(SHOT, AutoPlanner.toGarden());
        double front = end.x - HALF_LENGTH_IN;
        for (double bx : GARDEN_BALL_X) {
            assertTrue("intake front passes POLLEN at x " + bx, front <= bx);
        }
        assertTrue("POLLEN centre within the intake width",
                Math.abs(GARDEN_BALL_Y - GARDEN_LANE_Y) <= HALF_WIDTH_IN + 0.5);
        assertEquals("team, 12 Dec: the sweep ends with the robot's side on the audience wall",
                -WALL_IN, end.y - HALF_WIDTH_IN, 1e-9);
        assertTrue("and aims past it", GARDEN_SWEEP_LANE_Y < GARDEN_WALL_LANE_Y);
        Pose approach = AutoPlanner.toGarden().get(2).to;
        assertEquals("aims into the wall before the first POLLEN (12 Dec night: 2 in more)", GARDEN_WALL_LANE_Y, approach.y,
                1e-9);
        assertEquals(GARDEN_TOUCH_LANE_Y - GARDEN_EXTRA_WALL_IN, approach.y, 1e-9);
        assertEquals("stops with its side on the wall", -WALL_IN, AutoPlanner.toGarden().get(2).stop.y - HALF_WIDTH_IN,
                1e-9);
        assertTrue("intake 5 in short of the first POLLEN", approach.x - HALF_LENGTH_IN > GARDEN_BALL_X[GARDEN_BALL_X.length - 1]);
    }

    @Test
    public void everyRouteIsClear() {
        for (Start s : Start.values()) {
            assertNull(s.name(), AutoPlanner.routeProblem(start(s), AutoPlanner.toShot(s), null));
        }
        assertNull(AutoPlanner.routeProblem(SHOT, AutoPlanner.toGarden(), null));
        Pose gardenEnd = AutoPlanner.end(SHOT, AutoPlanner.toGarden());
        assertNull(AutoPlanner.routeProblem(gardenEnd, AutoPlanner.gardenToShot(), null));
    }

    /** Team, 12 Nov: at the GARDEN corner the robot comes 1-2 in back and forth along the wall, intake on. */
    @Test
    public void gardenWiggleIsShortStraightAndClear() {
        Pose corner = AutoPlanner.end(SHOT, AutoPlanner.toGarden());
        assertEquals("the sweep ends with the intake bumper on the RED wall", -WALL_IN, corner.x - HALF_LENGTH_IN, 1e-9);
        List<AutoPlanner.Leg> wiggle = AutoPlanner.gardenWiggle(corner);
        assertTrue("1-2 in", GARDEN_WIGGLE_IN >= 1.0 && GARDEN_WIGGLE_IN <= 2.0);
        Pose out = wiggle.get(0).to;
        assertEquals("straight back, away from the RED wall", corner.x + GARDEN_WIGGLE_IN, out.x, 1e-9);
        assertEquals(corner.y, out.y, 1e-9);
        assertEquals(corner.headingDeg, out.headingDeg, 1e-9);
        assertTrue("on the part of the lane the sweep already crossed", out.x <= GARDEN_SWEEP_SLOW_X);
        assertTrue("the move out is a plain move", !wiggle.get(0).intoWall());
        AutoPlanner.Leg in = wiggle.get(1);
        assertTrue("the move in pushes into the wall", in.intoWall());
        assertEquals(GARDEN_SWEEP_END_X, in.to.x, 1e-9);
        Pose back = AutoPlanner.end(corner, wiggle);
        assertEquals("the wall stops it at the corner again", corner.x, back.x, 1e-9);
        assertEquals(corner.y, back.y, 1e-9);
        for (AutoPlanner.Leg l : wiggle) {
            assertEquals(l.label, AutoPlanner.Action.INTAKE, l.action);
        }
        assertNull(AutoPlanner.routeProblem(corner, wiggle, null));
    }

    /** The back-off is measured from where the robot really stopped, and stays on the swept lane. */
    @Test
    public void gardenWiggleBacksOffFromWhereTheRobotStopped() {
        Pose corner = AutoPlanner.gardenCorner();
        Pose shortOfIt = new Pose(corner.x + 1.5, corner.y, corner.headingDeg);       // a POLLEN stopped it
        assertEquals(shortOfIt.x + GARDEN_WIGGLE_IN, AutoPlanner.gardenWiggle(shortOfIt).get(0).to.x, 1e-9);
        Pose pastTheAim = new Pose(GARDEN_SWEEP_END_X - 3, corner.y, corner.headingDeg); // odometry says through the wall
        assertEquals(GARDEN_SWEEP_END_X + GARDEN_WIGGLE_IN, AutoPlanner.gardenWiggle(pastTheAim).get(0).to.x, 1e-9);
        Pose farBack = new Pose(GARDEN_SWEEP_SLOW_X + 5, corner.y, corner.headingDeg);
        assertEquals(GARDEN_SWEEP_SLOW_X, AutoPlanner.gardenWiggle(farBack).get(0).to.x, 1e-9);
        Pose slightlyOffTheLane = new Pose(corner.x + 1, corner.y + 0.7, corner.headingDeg + 4);
        Pose out = AutoPlanner.gardenWiggle(slightlyOffTheLane).get(0).to;
        assertEquals("back on the touching lane (reachable: WIGGLE OUT ends at once)", GARDEN_TOUCH_LANE_Y, out.y, 1e-9);
        assertEquals("square to the wall", FACE_ALLIANCE_WALL, out.headingDeg, 1e-9);
    }

    /** Team, 13 Nov: the intake stopped ~2 in short of the wall; the sweep now aims past it and the wall stops it. */
    @Test
    public void gardenSweepPushesIntoTheWall() {
        List<AutoPlanner.Leg> garden = AutoPlanner.toGarden();
        AutoPlanner.Leg sweep = garden.get(garden.size() - 1);
        assertTrue(sweep.intoWall());
        assertEquals(AutoPlanner.Action.INTAKE, sweep.action);
        assertEquals("aims past the wall", GARDEN_PUSH_IN, sweep.stop.x - sweep.to.x, 1e-9);
        assertTrue("at least 2 in past the wall (it stopped 2 in short)", GARDEN_PUSH_IN >= 2.0);
        assertEquals("stops with the intake bumper on the wall", -WALL_IN, sweep.stop.x - HALF_LENGTH_IN, 1e-9);
        for (int i = 0; i < garden.size() - 1; i++) {
            if (garden.get(i).label.equals("GARDEN APPROACH")) {
                AutoPlanner.Leg approach = garden.get(i);
                assertTrue("the APPROACH may also be ended by the audience wall", approach.intoWall());
                assertEquals("aims GARDEN_EXTRA_WALL_IN into the audience wall", GARDEN_EXTRA_WALL_IN,
                        approach.stop.y - approach.to.y, 1e-9);
                Pose lineUp = garden.get(i - 1).to;
                AutoPlanner.Leg plain = new AutoPlanner.Leg("PLAIN", approach.stop, approach.speed, approach.action);
                assertEquals("the wall is beside it, not ahead: no wall settle time in the estimate",
                        AutoPlanner.legSec(lineUp, plain), AutoPlanner.legSec(lineUp, approach), 1e-9);
                continue;
            }
            assertTrue(garden.get(i).label + " is a plain leg", !garden.get(i).intoWall());
        }
        assertTrue("the wall settle time is in the estimate", AutoPlanner.legSec(sweep.stop, sweep)
                >= AutoPlanner.WALL_SETTLE_SEC + AutoPlanner.LEG_OVERHEAD_SEC - 1e-9);
    }

    /**
     * Still on the sweep counts as AT THE WALL only near the corner (pose error, a wedged POLLEN). Stopped out on the lane
     * (a robot in the way) it is BLOCKED like any other leg, and a plain leg is never "at a wall".
     */
    @Test
    public void wallContactOnlyNearTheCorner() {
        List<AutoPlanner.Leg> garden = AutoPlanner.toGarden();
        AutoPlanner.Leg sweep = garden.get(garden.size() - 1);
        Pose corner = AutoPlanner.gardenCorner();
        assertTrue(AutoPlanner.atWall(corner, sweep));
        assertTrue("2 in pose error", AutoPlanner.atWall(new Pose(corner.x - 2, corner.y, corner.headingDeg), sweep));
        assertTrue("2 in short", AutoPlanner.atWall(new Pose(corner.x + 2, corner.y, corner.headingDeg), sweep));
        assertTrue("a POLLEN wedged in front + 2 in pose error",
                AutoPlanner.atWall(new Pose(corner.x + 2.9 + 2, corner.y, corner.headingDeg), sweep));
        assertFalse("blocked out on the lane", AutoPlanner.atWall(new Pose(GARDEN_SWEEP_SLOW_X, corner.y, corner.headingDeg),
                sweep));
        assertFalse(AutoPlanner.atWall(new Pose(corner.x + 8, corner.y, corner.headingDeg), sweep));
        AutoPlanner.Leg approach = garden.get(garden.size() - 2);
        assertTrue("12 Dec: the APPROACH ends on the audience wall, so the wall may end it",
                AutoPlanner.atWall(approach.to, approach));
        assertFalse("but not far back on the lane", AutoPlanner.atWall(
                new Pose(approach.to.x + 8, approach.to.y, approach.to.headingDeg), approach));
        AutoPlanner.Leg in = AutoPlanner.gardenWiggle(corner).get(1);
        assertTrue("the moves in at the corner end at the wall too", AutoPlanner.atWall(corner, in));
    }

    /**
     * The camera aim's turn limit keeps the robot off the audience wall at the shot spot, even 0.5 in closer than planned
     * and 1 deg more turned: the planner footprint and the CAD robot (intake 9.76 in ahead of the centre, sides 8.9 in).
     */
    @Test
    public void aimLimitKeepsTheRobotOffTheWallAtTheShotSpot() {
        double yaw = AIM_MAX_YAW_DEG + 1.0;
        for (double sign : new double[]{-1, 1}) {
            Pose p = new Pose(SHOT.x, SHOT.y - 0.5, SHOT.headingDeg + sign * yaw);   // RED: audience wall at y = -WALL_IN
            for (double[] c : AutoPlanner.corners(p)) {
                assertTrue("planner corner off the wall", c[1] > -WALL_IN);
            }
        }
        double cadFront = 9.76, cadSide = 8.9, r = Math.toRadians(yaw);
        assertTrue("CAD robot corner off the wall",
                cadFront * Math.cos(r) + cadSide * Math.sin(r) < cadFront + SHOT_WALL_GAP_IN - 0.5);
    }

    /**
     * 12 Dec night: riding the wall, the intake drives into the POLLEN line. Stopped there on the SWEEP (or WIGGLE IN) =
     * the GARDEN is reached (corner dwell, backing off from where it stopped); stopped well before it = BLOCKED.
     */
    @Test
    public void stopAtThePollenLineCountsAsTheGarden() {
        List<AutoPlanner.Leg> garden = AutoPlanner.toGarden();
        AutoPlanner.Leg sweep = garden.get(garden.size() - 1);
        double firstPollenX = GARDEN_BALL_X[GARDEN_BALL_X.length - 1];
        Pose atFirst = new Pose(firstPollenX + AutoPlanner.POLLEN_RADIUS_IN + HALF_LENGTH_IN, GARDEN_TOUCH_LANE_Y,
                FACE_ALLIANCE_WALL);                            // intake touching the first POLLEN
        assertFalse("too far from the corner for AT THE WALL", AutoPlanner.atWall(atFirst, sweep));
        assertTrue(AutoPlanner.stoppedByPollen(atFirst, sweep));
        assertTrue("2 in pose error", AutoPlanner.stoppedByPollen(
                new Pose(atFirst.x + 2, atFirst.y + 1.5, atFirst.headingDeg + 5), sweep));
        assertTrue("further in, too", AutoPlanner.stoppedByPollen(new Pose(atFirst.x - 6, atFirst.y, 180), sweep));
        assertTrue("WIGGLE IN as well", AutoPlanner.stoppedByPollen(atFirst,
                AutoPlanner.gardenWiggle(atFirst).get(1)));
        assertEquals("the wiggle backs off from where it stopped", atFirst.x + GARDEN_WIGGLE_IN,
                AutoPlanner.gardenWiggle(atFirst).get(0).to.x, 1e-9);
        Pose before = new Pose(atFirst.x + 10, atFirst.y, FACE_ALLIANCE_WALL);
        assertFalse("10 in before the line: BLOCKED", AutoPlanner.stoppedByPollen(before, sweep) || AutoPlanner.atWall(before,
                sweep));
        assertFalse("at the sweep start (APPROACH stop): BLOCKED",
                AutoPlanner.stoppedByPollen(garden.get(garden.size() - 2).stop, sweep));
        assertFalse("off the wall lane", AutoPlanner.stoppedByPollen(new Pose(atFirst.x, atFirst.y + 6, 180), sweep));
        assertFalse("only the legs into the corner", AutoPlanner.stoppedByPollen(atFirst, garden.get(garden.size() - 2)));
        assertFalse(AutoPlanner.stoppedByPollen(atFirst, AutoPlanner.park(atFirst, Slot.B).get(0)));
    }

    /** Parking must work from wherever a step is cut short, without touching the partner in the other slot. */
    @Test
    public void parkIsClearFromAnywhereOnTheRoutes() {
        List<Pose> from = new ArrayList<>();
        for (Start s : Start.values()) {
            from.addAll(samples(start(s), AutoPlanner.toShot(s)));
        }
        from.addAll(samples(SHOT, AutoPlanner.toGarden()));
        Pose corner = AutoPlanner.end(SHOT, AutoPlanner.toGarden());
        from.addAll(samples(corner, AutoPlanner.gardenWiggle(corner)));
        from.addAll(samples(corner, AutoPlanner.gardenToShot()));
        assertTrue(from.size() > 100);
        for (Slot slot : Slot.values()) {
            for (Pose p : from) {
                List<AutoPlanner.Leg> legs = AutoPlanner.park(p, slot);
                assertNull("park " + slot + " from " + p, AutoPlanner.routeProblem(p, legs, slot.other()));
                Pose end = AutoPlanner.end(p, legs);
                assertEquals(slot(slot).x, end.x, 1e-9);
                assertEquals(slot(slot).y, end.y, 1e-9);
            }
        }
    }

    @Test
    public void fullPlanFitsWithParkingFirst() {
        for (Start s : Start.values()) {
            for (Slot slot : Slot.values()) {
                double t = AutoPlanner.estimateSec(start(s), AutoPlanner.toShot(s)) + FIRE_SEC;
                boolean garden = AutoPlanner.fits(t, SHOT, AutoPlanner.toGarden(), 1.5, slot, 24);
                if (s == Start.CELL_WALL) {
                    assertTrue(s + "/" + slot + ": GARDEN must fit after the first volley", garden);
                }
                Pose from = garden ? AutoPlanner.end(SHOT, AutoPlanner.toGarden()) : SHOT;
                if (garden) {
                    t += AutoPlanner.estimateSec(SHOT, AutoPlanner.toGarden()) + 1.5;
                }
                double parkStart = AutoPlanner.parkStartSec(from, slot, 24);
                double parkSec = AutoPlanner.estimateSec(from, AutoPlanner.park(from, slot));
                assertTrue(parkStart <= 24);
                assertTrue(s + "/" + slot + ": parked by " + (parkStart + parkSec),
                        parkStart + parkSec <= AutoPlanner.MATCH_SEC - AutoPlanner.PARK_MARGIN_SEC + 1e-9);
                assertTrue(s + "/" + slot + ": GARDEN done at " + t + " s", !garden || t < parkStart);
            }
        }
    }

    /** The time model against the 9 Nov BLUE runs (medians); it may be slower, never much faster. */
    @Test
    public void timeModelMatchesTheRobot() {
        Pose laneStart = new Pose(LANE_X, TURN_Y, FACE_ALLIANCE_WALL);
        double lane = AutoPlanner.legSec(laneStart, new AutoPlanner.Leg("LANE",
                new Pose(LANE_X, SLOT_A_Y, FACE_ALLIANCE_WALL), AutoPlanner.SPEED_PARK, AutoPlanner.Action.DRIVE));
        assertTrue("LANE 97.6 in: measured 3.9 s, model " + lane, lane >= 3.9 && lane <= 4.6);
        Pose gardenEnd = AutoPlanner.end(SHOT, AutoPlanner.toGarden());
        double back = AutoPlanner.legSec(gardenEnd, AutoPlanner.gardenToShot().get(0));
        assertTrue("BACK TURN: measured 1.46 s, model " + back, back >= 1.4 && back <= 2.0);
    }

    // ---- 14-15 Nov logs: 35 full CELL-wall runs (pre-loads + GARDEN + park), 33 of them to slot B ----
    private static final double LOG_FIRE_DONE_MED = 8.19, LOG_FIRE_DONE_P90 = 9.63;
    private static final double LOG_GARDEN_MED = 6.09, LOG_GARDEN_P90 = 6.78;     // FIRE done -> sweep at the wall
    private static final double LOG_PARK_B_MED = 5.02, LOG_PARK_B_P90 = 5.25;     // corner -> PARKED B
    private static final double LOG_PARK_B_MAX = 7.84;                            // 14 Nov 15:33: blocked on TO LANE
    private static final double GARDEN_RECHECK_SEC = 0.5;                         // op mode: fresh CELL frame before feed
    private static final double LOG_BACK_TURN = 1.46;                             // 9 Nov, at 0.60 (now 0.75)
    private static final double LOG_GARDEN_TURN = 1.10;                           // the same 18 in + 90 deg at 0.60
    private static final double LOG_AIM_SETTLE_FIRST = 1.9;                       // aim (CELL in view) + settle + pocket 1

    /** The planner's time model must never be faster than the robot was (it sets the park start). */
    @Test
    public void timeModelIsSlowerThanThe14NovLogs() {
        Pose corner = AutoPlanner.gardenCorner();
        double park = AutoPlanner.estimateSec(corner, AutoPlanner.park(corner, Slot.B));
        assertTrue("park B: logged median 5.02 / p90 5.25 s, model " + park,
                park >= LOG_PARK_B_P90 && park <= 1.3 * LOG_PARK_B_MED + 2 * AutoPlanner.TURN_SEC_PER_90
                        + AutoPlanner.LEG_OVERHEAD_SEC);                  // + the turn on the spot (13 Dec, not logged)
        double garden = AutoPlanner.estimateSec(SHOT, AutoPlanner.toGarden());
        assertTrue("GARDEN: logged median 6.09 / p90 6.78 s, model " + garden,
                garden >= LOG_GARDEN_P90 && garden <= 1.35 * LOG_GARDEN_MED);
        List<AutoPlanner.Leg> back = AutoPlanner.gardenToShot();
        assertTrue("BACK TURN (logged 1.46 s at a lower speed)", AutoPlanner.legSec(corner, back.get(0)) >= LOG_BACK_TURN);
        assertTrue("return to the shot spot (logged 1.10 s at 0.60 the other way)",
                AutoPlanner.legSec(GARDEN_TURN, back.get(1)) >= LOG_GARDEN_TURN);
    }

    /**
     * 13 Dec (coach: SAFE; the 12 Dec turn on TO LANE hit the HIVE): slot B goes TO TURN keeping 180, turns on the spot at
     * the open PARK_B_TURN point, then LANE at x -44 and PARK B straight in, at a CONSTANT heading 0 (no turn while it
     * drives). Clear from the GARDEN corner, the shot spot and the GARDEN TURN point, with the partner in A.
     */
    @Test
    public void parkBTurnsOnlyOnTheSpotAtTheOpenTurnPoint() {
        for (Pose from : new Pose[]{AutoPlanner.gardenCorner(), SHOT, GARDEN_TURN}) {
            List<AutoPlanner.Leg> legs = AutoPlanner.park(from, Slot.B);
            String labels = "";
            for (AutoPlanner.Leg l : legs) {
                labels += l.label + ",";
            }
            assertEquals("TO TURN,TURN,LANE,PARK B,", labels);
            AutoPlanner.Leg toTurn = legs.get(0), turn = legs.get(1);
            assertEquals(AutoPlanner.Heading.LINEAR, toTurn.heading);
            assertEquals("keeps the proven heading", FACE_ALLIANCE_WALL, toTurn.to.headingDeg, 1e-9);
            assertEquals(AutoPlanner.Heading.IN_PLACE, turn.heading);
            assertEquals(PARK_B_TURN.x, turn.to.x, 1e-9);
            assertEquals(PARK_B_TURN.y, turn.to.y, 1e-9);
            assertEquals(FACE_HIVE, turn.to.headingDeg, 1e-9);
            for (AutoPlanner.Leg l : legs.subList(2, legs.size())) {
                assertEquals(l.label + ": no turn while it drives", AutoPlanner.Heading.CONSTANT, l.heading);
                assertEquals(FACE_HIVE, l.to.headingDeg, 1e-9);
            }
            assertEquals(PARK_B_LANE_X, legs.get(2).to.x, 1e-9);
            Pose end = AutoPlanner.end(from, legs);
            assertEquals(PARK_X, end.x, 1e-9);
            assertEquals(SLOT_B_Y, end.y, 1e-9);
            assertEquals(FACE_HIVE, end.headingDeg, 1e-9);
            assertNull("from " + from, AutoPlanner.routeProblem(from, legs, Slot.A));
        }
        double spin = Math.hypot(HALF_LENGTH_IN, HALF_WIDTH_IN) + 1.5;
        Pose tp = PARK_B_TURN;
        assertTrue("our wall", tp.x + WALL_IN >= spin && tp.x + WALL_IN >= 22);
        assertTrue("audience wall", tp.y + WALL_IN >= spin && tp.y + WALL_IN >= 22);
        assertTrue("HIVE frame", Math.hypot(Math.max(0, -HIVE_HALF_X_IN - tp.x), Math.max(0, -HIVE_HALF_Y_IN - tp.y))
                >= Math.max(spin, 22));
        FieldMap.Place f3 = FieldMap.Place.FLOWER_3;
        assertTrue("FLOWER_3", Math.hypot(f3.x - tp.x, f3.y - tp.y) - FLOWER_RADIUS_IN >= Math.max(spin, 22));
        assertEquals("lane: the robot's side 10.25 in from the HIVE frame", 10.25,
                -HIVE_HALF_X_IN - (PARK_B_LANE_X + HALF_WIDTH_IN), 1e-9);
        Pose blueTurn = PARK_B_TURN.forAlliance(Alliance.BLUE);
        assertEquals(-PARK_B_TURN.x, blueTurn.x, 1e-9);
        assertEquals(-PARK_B_TURN.y, blueTurn.y, 1e-9);
    }

    /** A re-plan (blocked, or a Pinpoint re-follow) keeps the rule: turned = straight on at 0; mid-turn = finish there. */
    @Test
    public void parkBReplanTurnsOnlyAtTheTurnPoint() {
        List<AutoPlanner.Leg> onLane = AutoPlanner.park(new Pose(PARK_B_LANE_X, 0, 2), Slot.B);
        assertEquals(2, onLane.size());
        for (AutoPlanner.Leg l : onLane) {
            assertEquals(AutoPlanner.Heading.CONSTANT, l.heading);
        }
        List<AutoPlanner.Leg> midTurn = AutoPlanner.park(new Pose(PARK_B_TURN.x + 1, PARK_B_TURN.y, 90), Slot.B);
        assertEquals("TURN", midTurn.get(0).label);
        assertEquals(AutoPlanner.Heading.IN_PLACE, midTurn.get(0).heading);
        Pose s2 = START_ALLIANCE_WALL;                          // S2 cut short: across to the lane, down it, then turn
        List<AutoPlanner.Leg> fromS2 = AutoPlanner.park(s2, Slot.B);
        assertEquals("TO LANE", fromS2.get(0).label);
        assertNull(AutoPlanner.routeProblem(s2, fromS2, Slot.A));
        assertEquals("slot A unchanged (facing our wall)", FACE_ALLIANCE_WALL,
                AutoPlanner.end(SHOT, AutoPlanner.park(SHOT, Slot.A)).headingDeg, 1e-9);
    }

    /**
     * The turn costs time: the park start (when the GARDEN corner dwell stops) moves earlier by the estimate, and a park
     * from a late GARDEN (p90 times) on a weak battery (1.22 x the estimate, 13 Nov) still ends before the 29.7 s stop.
     */
    @Test
    public void parkBDeadlineIncludesTheTurn() {
        Pose corner = AutoPlanner.gardenCorner();
        double est = AutoPlanner.estimateSec(corner, AutoPlanner.park(corner, Slot.B));
        assertTrue("the turn on the spot is in the estimate: " + est,
                est >= AutoPlanner.TURN_SEC_PER_90 * 2 + AutoPlanner.LEG_OVERHEAD_SEC);
        double start = AutoPlanner.parkStartSec(corner, Slot.B, 24);
        assertEquals(AutoPlanner.MATCH_SEC - AutoPlanner.PARK_MARGIN_SEC - est, start, 1e-9);
        double lateSweep = LOG_FIRE_DONE_P90 + LOG_GARDEN_P90;
        assertTrue("the GARDEN still fits a late run", lateSweep < start);
        assertTrue("parked by " + (start + 1.22 * est), start + 1.22 * est <= AutoPlanner.MATCH_SEC - 0.3);
    }

    /** GPT review 12 Dec: slot A never takes the GARDEN volley, however early the sweep ends (INIT and the op mode). */
    @Test
    public void gardenVolleyIsSlotBOnly() {
        Pose corner = AutoPlanner.gardenCorner();
        assertFalse(AutoPlanner.stretchAllowed(Slot.A));
        assertTrue(AutoPlanner.stretchAllowed(Slot.B));
        for (double t : new double[]{5, 10.5, 11.5, 14}) {
            assertTrue(Double.isNaN(AutoPlanner.stretchWiggleEndSec(t, corner, Slot.A, 27)));
            assertFalse(AutoPlanner.stretchFits(t, corner, Slot.A, 27));
        }
        assertFalse(Double.isNaN(AutoPlanner.stretchWiggleEndSec(11.5, corner, Slot.B, 24)));
    }

    /** Parking always wins: late at the corner = no GARDEN volley; the dwell shrinks to what still fits. */
    @Test
    public void gardenVolleySkippedOrShortenedWhenLate() {
        Pose corner = AutoPlanner.gardenCorner();
        double by = AutoPlanner.stretchReturnBySec(corner, Slot.B, 24);
        assertEquals("early: the full stretch dwell", 10 + AutoPlanner.STRETCH_DWELL_SEC,
                AutoPlanner.stretchWiggleEndSec(10, corner, Slot.B, 24), 1e-9);
        double nearly = by - 0.5;
        assertEquals("near the limit: shortened", by - AutoPlanner.STRETCH_CUSHION_SEC,
                AutoPlanner.stretchWiggleEndSec(nearly, corner, Slot.B, 24), 1e-9);
        assertEquals("at the limit: no dwell, straight back", by - 0.1,
                AutoPlanner.stretchWiggleEndSec(by - 0.1, corner, Slot.B, 24), 1e-9);
        assertTrue(Double.isNaN(AutoPlanner.stretchWiggleEndSec(by + 0.01, corner, Slot.B, 24)));
        assertTrue(AutoPlanner.stretchFits(by, corner, Slot.B, 24));
        assertFalse(AutoPlanner.stretchFits(by + 0.01, corner, Slot.B, 24));
        assertTrue("reserve included: stricter than the plain fit", AutoPlanner.fits(by + 0.5, corner,
                AutoPlanner.gardenToShot(), AutoPlanner.STRETCH_MIN_FIRE_SEC, Slot.B, 24));
        assertTrue("an earlier park-by moves it earlier", AutoPlanner.stretchReturnBySec(corner, Slot.B, 18) < by);
        assertTrue("the park from the shot spot still ends in time",
                AutoPlanner.stretchEndSec(SHOT, Slot.B, 24) + AutoPlanner.estimateSec(SHOT, AutoPlanner.park(SHOT, Slot.B))
                        <= AutoPlanner.MATCH_SEC - AutoPlanner.PARK_MARGIN_SEC - AutoPlanner.STRETCH_PARK_RESERVE_SEC
                        + 1e-9);
    }

    /** The return legs: clear of the HIVE / FLOWERs / BLUE side, faster than before but slower than the park lane. */
    @Test
    public void gardenVolleyReturnIsClearAndModeratelyFaster() {
        List<AutoPlanner.Leg> back = AutoPlanner.gardenToShot();
        for (Pose from : samples(AutoPlanner.gardenCorner(), AutoPlanner.gardenWiggle(AutoPlanner.gardenCorner()))) {
            assertNull(AutoPlanner.routeProblem(from, back, null));
            assertNull("park after the volley", AutoPlanner.routeProblem(SHOT, AutoPlanner.park(SHOT, Slot.B), Slot.A));
        }
        assertEquals(AutoPlanner.Action.INTAKE, back.get(0).action);
        assertEquals(SHOT.x, AutoPlanner.end(GARDEN_TURN, back).x, 1e-9);
        assertEquals(SHOT.y, AutoPlanner.end(GARDEN_TURN, back).y, 1e-9);
        assertTrue(back.get(0).speed <= 0.8 && back.get(1).speed <= 0.5 && back.get(1).speed > AutoPlanner.SPEED_SHOT);
        assertTrue("the sweep stays slow (it collects)", AutoPlanner.SPEED_SWEEP <= 0.15);
    }

    /** Slot A: the robot passes slot B slowly, where the partner may already be parked. */
    @Test
    public void slotAPassesSlotBSlowly() {
        for (Pose from : new Pose[]{SHOT, AutoPlanner.end(SHOT, AutoPlanner.toGarden()), START_ALLIANCE_WALL}) {
            List<AutoPlanner.Leg> legs = AutoPlanner.park(from, Slot.A);
            Pose p = from;
            for (AutoPlanner.Leg l : legs) {
                boolean besideB = Math.abs(l.to.x - LANE_X) < 0.01 && Math.abs(p.x - LANE_X) < 0.01
                        && Math.max(p.y, l.to.y) > SLOT_B_Y - 2 * HALF_WIDTH_IN
                        && Math.min(p.y, l.to.y) < SLOT_B_Y + 2 * HALF_WIDTH_IN;
                if (besideB) {
                    assertEquals("leg " + l.label + " from " + from, AutoPlanner.SPEED_PASS, l.speed, 1e-9);
                }
                p = l.to;
            }
            assertNull(AutoPlanner.routeProblem(from, legs, Slot.B));
        }
        for (AutoPlanner.Leg l : AutoPlanner.park(SHOT, Slot.B)) {
            assertTrue("slot B never slows down", l.speed == AutoPlanner.SPEED_PARK);
        }
    }

    @Test
    public void parkStartMovesEarlierForALongDrive() {
        Pose far = SHOT;
        double est = AutoPlanner.estimateSec(far, AutoPlanner.park(far, Slot.A));
        assertEquals(Math.min(29.0, AutoPlanner.MATCH_SEC - AutoPlanner.PARK_MARGIN_SEC - est),
                AutoPlanner.parkStartSec(far, Slot.A, 29.0), 1e-9);
        assertTrue(AutoPlanner.parkStartSec(far, Slot.A, 29.0) < 29.0);
        assertEquals(10.0, AutoPlanner.parkStartSec(far, Slot.A, 10.0), 1e-9);
    }

    @Test
    public void blueIsRedTurnedAboutTheCentre() {
        Pose red = START_CELL_WALL;
        Pose blue = red.forAlliance(Alliance.BLUE);
        assertEquals(-red.x, blue.x, 1e-9);
        assertEquals(-red.y, blue.y, 1e-9);
        assertEquals(90, blue.headingDeg, 1e-9);
        assertTrue("BLUE start on the BLUE side", blue.x - HALF_WIDTH_IN > 0);
        Pose p = new Pose(-20, 33, 170);
        Pose back = p.mirror().mirror();
        assertEquals(p.x, back.x, 1e-9);
        assertEquals(p.y, back.y, 1e-9);
        assertEquals(p.headingDeg, back.headingDeg, 1e-9);
    }

    @Test
    public void footprintCheckCatchesProblems() {
        assertTrue(AutoPlanner.footprintProblem(new Pose(-20, 0, 0), null).contains("HIVE"));
        assertTrue(AutoPlanner.footprintProblem(new Pose(-5, -55, 90), null).contains("opponent"));
        assertTrue(AutoPlanner.footprintProblem(new Pose(-65, -40, 0), null).contains("outside"));
        FieldMap.Place f3 = FieldMap.Place.FLOWER_3;
        assertTrue(AutoPlanner.footprintProblem(new Pose(f3.x + 12, f3.y, 180), null).contains("Flower"));
        assertTrue(AutoPlanner.footprintProblem(new Pose(-45, SLOT_B_Y, 180), Slot.B).contains("partner"));
    }

    /** A blocked park re-plans from where it stopped: it must stay clear and never back out to the lane once in. */
    @Test
    public void parkReplanFromAlongTheParkRoute() {
        Pose gardenEnd = AutoPlanner.end(SHOT, AutoPlanner.toGarden());
        Pose[] origins = {SHOT, gardenEnd, START_ALLIANCE_WALL, START_CELL_WALL};
        for (Slot slot : Slot.values()) {
            assertTrue("a parked robot counts as in the zone", AutoPlanner.partlyInZone(slot(slot)));
            for (Pose o : origins) {
                for (Pose p : samples(o, AutoPlanner.park(o, slot))) {
                    List<AutoPlanner.Leg> legs = AutoPlanner.park(p, slot);
                    assertNull("replan " + slot + " from " + p, AutoPlanner.routeProblem(p, legs, slot.other()));
                    if (p.x < AutoField.LANE_X - 0.5 && Math.abs(p.y - slot(slot).y) < 1) {
                        assertEquals("straight in from " + p, 1, legs.size());
                    }
                }
            }
        }
        assertTrue(!AutoPlanner.partlyInZone(new Pose(LANE_X, SLOT_A_Y, FACE_ALLIANCE_WALL)));
    }

    /** GPT review 14 Nov: the bounding box of a turned robot reached into the zone while no part of the robot did. */
    @Test
    public void partlyInZoneUsesTheRealFootprint() {
        Pose turnedShort = new Pose(-50.1, SLOT_B_Y, 165);
        double minX = Double.MAX_VALUE, minY = Double.MAX_VALUE, maxY = -Double.MAX_VALUE;
        for (double[] k : AutoPlanner.corners(turnedShort)) {
            minX = Math.min(minX, k[0]);
            minY = Math.min(minY, k[1]);
            maxY = Math.max(maxY, k[1]);
        }
        assertTrue("its box reaches into the zone", ZONE_INNER_X - minX >= AutoPlanner.PARKED_MIN_OVERLAP_IN
                && Math.min(maxY, ZONE_Y_MAX) - Math.max(minY, ZONE_Y_MIN) >= AutoPlanner.PARKED_MIN_OVERLAP_IN);
        assertFalse("but the robot doesn't", AutoPlanner.partlyInZone(turnedShort));
        assertTrue("6 in further a corner is in", AutoPlanner.partlyInZone(new Pose(-56.0, SLOT_B_Y, 165)));
        assertFalse(AutoPlanner.partlyInZone(new Pose(-52.0, SLOT_B_Y, FACE_ALLIANCE_WALL)));   // square: 1.9 in, as before
        assertTrue(AutoPlanner.partlyInZone(new Pose(-52.2, SLOT_B_Y, FACE_ALLIANCE_WALL)));    // 2.1 in
    }

    /** Poses along the legs, up to where the robot really stops (the wall, on a leg into a wall). */
    private static List<Pose> samples(Pose from, List<AutoPlanner.Leg> legs) {
        List<Pose> out = new ArrayList<>();
        Pose p = from;
        for (AutoPlanner.Leg l : legs) {
            double dh = normalizeDeg(l.stop.headingDeg - p.headingDeg);
            for (int i = 0; i <= 10; i++) {
                double t = i / 10.0;
                out.add(new Pose(p.x + t * (l.stop.x - p.x), p.y + t * (l.stop.y - p.y), p.headingDeg + t * dh));
            }
            p = l.stop;
        }
        return out;
    }
}
