package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.AutoField.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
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
        assertEquals("on the wall before the first POLLEN (review 12 Dec)", GARDEN_WALL_LANE_Y, approach.y, 1e-9);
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
        assertEquals("back on the wall lane", GARDEN_WALL_LANE_Y, out.y, 1e-9);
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
                assertEquals("but aims exactly at its stop", 0, approach.to.distanceTo(approach.stop), 1e-9);
                assertEquals("so no wall settle time in the estimate",
                        AutoPlanner.LEG_OVERHEAD_SEC, AutoPlanner.legSec(approach.stop, approach), 1e-9);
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
     * Team, 12 Dec: TeleOp field-centric only works when the intake faces the HIVE after AUTO. From the GARDEN corner the
     * park turns 180 deg on TO LANE, only once the robot could spin clear of both walls (open floor at the audience end
     * of the lane), and drives the lane and into the slot already facing the HIVE. It costs the planner ~0.5 s.
     */
    @Test
    public void parkFromTheGardenTurnsToTheHiveOnTheWayToTheLane() {
        Pose corner = AutoPlanner.gardenCorner();
        for (Slot slot : Slot.values()) {
            List<AutoPlanner.Leg> legs = AutoPlanner.park(corner, slot);
            AutoPlanner.Leg toLane = legs.get(0);
            assertEquals("TO LANE", toLane.label);
            assertEquals(FACE_HIVE, toLane.to.headingDeg, 1e-9);
            double length = corner.distanceTo(toLane.to);
            double[] w = toLane.turnWindow(length);
            assertTrue("not at the corner: it starts turning off the walls", w[0] > 0.2 && w[1] == 1);
            Pose turnStart = new Pose(corner.x + w[0] * (toLane.to.x - corner.x),
                    corner.y + w[0] * (toLane.to.y - corner.y), corner.headingDeg);
            assertTrue(AutoPlanner.spinClear(turnStart.x, turnStart.y, slot.other()));
            assertTrue("at least 8 in to turn", (w[1] - w[0]) * length >= AutoPlanner.MIN_TURN_WINDOW_IN);
            for (AutoPlanner.Leg l : legs.subList(1, legs.size())) {
                assertEquals(l.label + " already faces the HIVE", FACE_HIVE, l.to.headingDeg, 1e-9);
            }
            assertNull("both ways round (Pedro picks either for 180 deg)",
                    AutoPlanner.routeProblem(corner, legs, slot.other()));
            AutoPlanner.Leg noTurn = new AutoPlanner.Leg("TO LANE", new Pose(toLane.to.x, toLane.to.y, FACE_ALLIANCE_WALL),
                    AutoPlanner.SPEED_PARK, AutoPlanner.Action.DRIVE);
            double cost = AutoPlanner.legSec(corner, toLane) - AutoPlanner.legSec(corner, noTurn);
            assertTrue("the turn costs " + cost + " s", cost > 0 && cost <= AutoPlanner.TURN_SEC_PER_90 + 1e-9);
        }
        assertTrue("the shot spot: a 90 deg turn as before, now the other way",
                AutoPlanner.park(SHOT, Slot.B).get(0).turnWindow(30)[0] == 0);
    }

    /** Where the robot may turn on the spot: open floor at the audience end of the lane, not beside the HIVE / a wall. */
    @Test
    public void spinClearOnlyWhereThereIsRoom() {
        assertTrue(AutoPlanner.spinClear(LANE_X, TURN_Y, Slot.A));
        assertFalse("beside the HIVE frame", AutoPlanner.spinClear(LANE_X, 0, null));
        assertFalse("at the GARDEN corner", AutoPlanner.spinClear(AutoPlanner.gardenCorner().x,
                AutoPlanner.gardenCorner().y, null));
        assertFalse("in the slot, next to the wall", AutoPlanner.spinClear(PARK_X, SLOT_B_Y, null));
        assertFalse("next to the partner in slot B", AutoPlanner.spinClear(-45, SLOT_B_Y, Slot.B));
        Pose besideHive = new Pose(LANE_X, 0, FACE_ALLIANCE_WALL);
        List<AutoPlanner.Leg> spinHere = java.util.Arrays.asList(new AutoPlanner.Leg("SPIN",
                new Pose(LANE_X, 0, FACE_HIVE), AutoPlanner.SPEED_PARK, AutoPlanner.Action.DRIVE));
        assertTrue(AutoPlanner.routeProblem(besideHive, spinHere, null).contains("HIVE"));
    }

    /**
     * No room to turn on the way to the lane (beside the HIVE, the partner in B close by): the robot keeps facing the RED
     * wall along the lane and turns on the PARK leg, between the HIVE side and the wall, done before it is near the wall.
     */
    @Test
    public void parkTurnsOnTheParkLegWhenTheLaneHasNoRoom() {
        Pose from = START_ALLIANCE_WALL;                       // shoot OFF from S2, slot A, partner in B
        List<AutoPlanner.Leg> legs = AutoPlanner.park(from, Slot.A);
        AutoPlanner.Leg in = legs.get(legs.size() - 1);
        for (AutoPlanner.Leg l : legs.subList(0, legs.size() - 1)) {
            assertEquals(l.label + " still faces the RED wall", FACE_ALLIANCE_WALL, l.to.headingDeg, 1e-9);
        }
        assertEquals(FACE_HIVE, in.to.headingDeg, 1e-9);
        double[] w = in.turnWindow(LANE_X - PARK_X);
        double doneX = LANE_X + w[1] * (PARK_X - LANE_X);
        assertTrue("turned before the wall: x " + doneX, AutoPlanner.spinClear(doneX, SLOT_A_Y, Slot.B));
        assertNull(AutoPlanner.routeProblem(from, legs, Slot.B));
        Pose blockedMidTurn = new Pose(-48, SLOT_A_Y, 90);
        List<AutoPlanner.Leg> replan = AutoPlanner.park(blockedMidTurn, Slot.A);
        assertEquals("straight on in", 1, replan.size());
        assertNull(AutoPlanner.routeProblem(blockedMidTurn, replan, Slot.B));
    }

    /** The planner's turn window, measured back from the target, holds when the op mode starts the path again nearer. */
    @Test
    public void turnWindowHoldsWhenThePathStartsAgainNearer() {
        Pose corner = AutoPlanner.gardenCorner();
        AutoPlanner.Leg toLane = AutoPlanner.park(corner, Slot.B).get(0);
        double length = corner.distanceTo(toLane.to);
        double[] w = toLane.turnWindow(length);
        double startToGo = (1 - w[0]) * length;
        double[] again = toLane.turnWindow(length - 3);         // 3 in on, a Pinpoint fault re-follows the leg
        assertEquals(startToGo, (1 - again[0]) * (length - 3), 1e-9);
        assertEquals("1 in before the lane point: turns over the rest", 0, toLane.turnWindow(1.0)[0], 1e-9);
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
        Pose atFirst = new Pose(firstPollenX + AutoPlanner.POLLEN_RADIUS_IN + HALF_LENGTH_IN, GARDEN_WALL_LANE_Y,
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

    /**
     * GPT review 12 Dec: a PARK leg resumed after a Pinpoint fault at x -57.5 still turned 60 deg spread the rest of the
     * turn over the last inches to the wall (a corner at x -70.79). The op mode's re-follow check catches it and park()
     * turns out toward the lane first, where the robot can spin, then drives straight in.
     */
    @Test
    public void parkResumedMidTurnNearTheWallTurnsWhereThereIsRoom() {
        Pose resumed = new Pose(-57.5, SLOT_A_Y, 60);
        List<AutoPlanner.Leg> parkLeg = AutoPlanner.park(new Pose(LANE_X, SLOT_A_Y, FACE_ALLIANCE_WALL), Slot.A);
        AutoPlanner.Leg in = parkLeg.get(parkLeg.size() - 1);
        assertTrue("the plain resume hits the wall",
                AutoPlanner.routeProblem(resumed, java.util.Collections.singletonList(in), Slot.B).contains("outside"));
        List<AutoPlanner.Leg> legs = AutoPlanner.park(resumed, Slot.A);
        assertEquals("TURN OUT", legs.get(0).label);
        assertNull(AutoPlanner.routeProblem(resumed, legs, Slot.B));
        Pose end = AutoPlanner.end(resumed, legs);
        assertEquals(PARK_X, end.x, 1e-9);
        assertEquals(FACE_HIVE, end.headingDeg, 1e-9);
        for (Slot s : Slot.values()) {
            for (double x : new double[]{-59.5, -58.5, -57.5, -57.0, -56.0, -54.0, -50.0}) {
                for (double h : new double[]{30, 60, 90, 120, 150, -60, -120}) {
                    Pose p = new Pose(x, slot(s).y, h);
                    if (AutoPlanner.footprintProblem(p, s.other()) != null) {
                        continue;                               // can't be there (a corner through the wall)
                    }
                    assertNull(s + " from " + p, AutoPlanner.routeProblem(p, AutoPlanner.park(p, s), s.other()));
                }
            }
        }
        Pose spinClearButNotWhileDriving = new Pose(-57.0, SLOT_A_Y, 60);   // GPT review round 2
        assertTrue(AutoPlanner.spinClear(spinClearButNotWhileDriving.x, spinClearButNotWhileDriving.y, Slot.B));
        assertNotNull("the plain resume hits the wall", AutoPlanner.routeProblem(spinClearButNotWhileDriving,
                java.util.Collections.singletonList(in), Slot.B));
        assertEquals("TURN OUT", AutoPlanner.park(spinClearButNotWhileDriving, Slot.A).get(0).label);
    }

    /**
     * Review 12 Dec: park() falls back step by step, each fallback only when it passes the footprint check. No TURN OUT:
     * a turn on the spot where it could spin; no room for that either: the park keeping the heading; nothing passes:
     * the plain park (the proven behaviour; a hold could wait out AUTO), logged by the op mode.
     */
    @Test
    public void parkNeverReturnsARejectedRoute() {
        Pose turnHere = new Pose(-42.0, -25.5, -120);
        List<AutoPlanner.Leg> here = AutoPlanner.park(turnHere, Slot.A);
        assertEquals(AutoPlanner.TURN_HERE, here.get(0).label);
        assertEquals(turnHere.x, here.get(0).to.x, 1e-9);
        assertEquals(turnHere.y, here.get(0).to.y, 1e-9);
        assertNull(AutoPlanner.routeProblem(turnHere, here, Slot.B));
        Pose noRoom = new Pose(-61.5, -1.5, -90);
        List<AutoPlanner.Leg> keep = AutoPlanner.park(noRoom, Slot.A);
        assertEquals("PARK without the turn", -90, AutoPlanner.end(noRoom, keep).headingDeg, 1e-9);
        assertNull(AutoPlanner.routeProblem(noRoom, keep, Slot.B));
        for (Pose p : new Pose[]{new Pose(-58.5, -1.5, -75), new Pose(-37.1, -28.25, -15)}) {
            for (Slot s : Slot.values()) {
                List<AutoPlanner.Leg> plain = AutoPlanner.park(p, s);
                assertFalse("nothing passes: the plain park, never a hold (" + p + ")", plain.isEmpty());
                Pose end = AutoPlanner.end(p, plain);
                assertEquals(slot(s).x, end.x, 1e-9);
                assertEquals(FACE_HIVE, end.headingDeg, 1e-9);
            }
        }
        int unchecked = 0, all = 0;
        for (Slot s : Slot.values()) {
            for (double x = -61.5; x <= -10; x += 4.5) {
                for (double y = -61.5; y <= 61.5; y += 4.5) {
                    for (double h = -150; h <= 180; h += 30) {
                        Pose p = new Pose(x, y, h);
                        if (AutoPlanner.footprintProblem(p, s.other()) == null) {
                            all++;
                            List<AutoPlanner.Leg> legs = AutoPlanner.park(p, s);
                            assertFalse(legs.isEmpty());
                            if (AutoPlanner.routeProblem(p, legs, s.other()) != null) {
                                unchecked++;
                                assertFalse("a fallback is only returned when it passes",
                                        legs.get(0).label.equals("TURN OUT")
                                                || legs.get(0).label.equals(AutoPlanner.TURN_HERE));
                            }
                        }
                    }
                }
            }
        }
        assertTrue("unchecked plain parks are rare: " + unchecked + " of " + all, unchecked * 50 < all);
    }

    /**
     * GPT review 12 Dec: from (-37, -21.25) at -65 deg (inside the HIVE margin) the plain park's TO LANE overlapped the
     * HIVE; a short BACK OFF at the current heading first, then a checked park.
     */
    @Test
    public void tightStartBacksOffBeforeTheCheckedPark() {
        for (Pose p : new Pose[]{new Pose(-37, -21.25, -65), new Pose(-36.9, 0, -105), new Pose(-37.1, -28.25, -15)}) {
            for (Slot s : Slot.values()) {
                List<AutoPlanner.Leg> legs = AutoPlanner.park(p, s);
                Pose end = AutoPlanner.end(p, legs);
                assertEquals(slot(s).x, end.x, 1e-9);
                assertEquals(slot(s).y, end.y, 1e-9);
                if (legs.get(0).label.equals(AutoPlanner.BACK_OFF)) {
                    AutoPlanner.Leg back = legs.get(0);
                    assertTrue("short", p.distanceTo(back.to) <= 6.0 + 1e-9);
                    assertEquals("at the current heading", p.headingDeg, back.to.headingDeg, 1e-9);
                    assertNull(AutoPlanner.footprintProblem(back.to, s.other()));
                    assertNull(s + " from " + p, AutoPlanner.routeProblem(back.to, legs.subList(1, legs.size()),
                            s.other()));
                }
            }
        }
        List<AutoPlanner.Leg> probe = AutoPlanner.park(new Pose(-37, -21.25, -65), Slot.B);
        assertEquals(AutoPlanner.BACK_OFF, probe.get(0).label);
        Pose corner = AutoPlanner.gardenCorner();
        assertFalse("normal parks unchanged", AutoPlanner.park(corner, Slot.B).get(0).label.equals(AutoPlanner.BACK_OFF));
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
                assertEquals("intake toward the HIVE (TeleOp field-centric)", FACE_HIVE, end.headingDeg, 1e-9);
            }
        }
    }

    @Test
    public void fullPlanFitsWithParkingFirst() {
        for (Start s : Start.values()) {
            for (Slot slot : Slot.values()) {
                // Slot A (park ~10.4 s with the slow pass beside B and, since 12 Dec, the turn to the HIVE): the GARDEN
                // fits on a median pre-load volley (14-15 Nov logs), no longer on the slow 8 s one (by 0.01 s)
                double t = slot == Slot.A && s == Start.CELL_WALL ? LOG_FIRE_DONE_MED
                        : AutoPlanner.estimateSec(start(s), AutoPlanner.toShot(s)) + FIRE_SEC;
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
                park >= LOG_PARK_B_P90 && park <= 1.3 * LOG_PARK_B_MED);
        double garden = AutoPlanner.estimateSec(SHOT, AutoPlanner.toGarden());
        assertTrue("GARDEN: logged median 6.09 / p90 6.78 s, model " + garden,
                garden >= LOG_GARDEN_P90 && garden <= 1.35 * LOG_GARDEN_MED);
        List<AutoPlanner.Leg> back = AutoPlanner.gardenToShot();
        assertTrue("BACK TURN (logged 1.46 s at a lower speed)", AutoPlanner.legSec(corner, back.get(0)) >= LOG_BACK_TURN);
        assertTrue("return to the shot spot (logged 1.10 s at 0.60 the other way)",
                AutoPlanner.legSec(GARDEN_TURN, back.get(1)) >= LOG_GARDEN_TURN);
    }

    /**
     * GARDEN volley plan on the logged times (slot B; slot A never takes it): at the median it goes back and has time to
     * fire; on a late run it is skipped at the corner. The park ends in time even with the logged block (7.84 s).
     */
    @Test
    public void gardenVolleyTimelineOnTheLoggedTimes() {
        Pose corner = AutoPlanner.gardenCorner();
        double sweepEnd = LOG_FIRE_DONE_MED + LOG_GARDEN_MED;
        double wiggleEnd = AutoPlanner.stretchWiggleEndSec(sweepEnd, corner, Slot.B, 24);
        double volleyEnd = AutoPlanner.stretchEndSec(SHOT, Slot.B, 24);
        assertFalse("median run: the GARDEN volley fits", Double.isNaN(wiggleEnd));
        assertTrue(wiggleEnd >= sweepEnd && wiggleEnd - sweepEnd <= AutoPlanner.STRETCH_DWELL_SEC + 1e-9);
        assertTrue("the op mode's check after the dwell agrees", AutoPlanner.stretchFits(wiggleEnd, corner, Slot.B, 24));
        double back = LOG_BACK_TURN + LOG_GARDEN_TURN + 0.4;              // logged legs, slower speeds
        double feedFrom = wiggleEnd + back + LOG_AIM_SETTLE_FIRST + GARDEN_RECHECK_SEC;
        assertTrue("feed time before the park start: " + (volleyEnd - feedFrom), volleyEnd - feedFrom >= 1.0);
        assertTrue("parked by " + (volleyEnd + LOG_PARK_B_P90), volleyEnd + LOG_PARK_B_P90
                <= AutoPlanner.MATCH_SEC - AutoPlanner.PARK_MARGIN_SEC - AutoPlanner.STRETCH_PARK_RESERVE_SEC + 1e-9);
        double late = LOG_FIRE_DONE_P90 + LOG_GARDEN_P90;
        assertTrue("p90 run (" + late + " s): skipped at the corner",
                Double.isNaN(AutoPlanner.stretchWiggleEndSec(late, corner, Slot.B, 24)));
    }

    /**
     * GPT review 12 Dec: the blocked park of 14 Nov 15:33 (7.84 s) from the plain park start (21.97 s) ended at 29.8 s,
     * past the 29.7 s stop of the park drive. The GARDEN volley plan's park starts STRETCH_PARK_RESERVE_SEC earlier.
     */
    @Test
    public void gardenVolleyParkSurvivesTheLoggedBlock() {
        double stop = AutoPlanner.MATCH_SEC - 0.3;                         // BioBuzzPedroAutoBase.park: drive stops
        assertTrue("without the reserve it would not park", AutoPlanner.parkStartSec(SHOT, Slot.B, 24) + LOG_PARK_B_MAX
                > stop);
        double parked = AutoPlanner.stretchEndSec(SHOT, Slot.B, 24) + LOG_PARK_B_MAX;
        assertTrue("blocked park ends at " + parked, parked <= stop - 0.5);
        for (Slot s : Slot.values()) {                                    // the default plan's own deadline unchanged
            assertEquals(AutoPlanner.parkStartSec(SHOT, s, 24) - AutoPlanner.STRETCH_PARK_RESERVE_SEC,
                    AutoPlanner.stretchEndSec(SHOT, s, 24), 1e-9);
        }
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

    /** Poses along the legs, up to where the robot really stops (the wall, on a leg into a wall), turning in each window. */
    private static List<Pose> samples(Pose from, List<AutoPlanner.Leg> legs) {
        List<Pose> out = new ArrayList<>();
        Pose p = from;
        for (AutoPlanner.Leg l : legs) {
            double dh = normalizeDeg(l.stop.headingDeg - p.headingDeg);
            double length = p.distanceTo(l.to);
            for (int i = 0; i <= 10; i++) {
                double t = i / 10.0;
                double x = p.x + t * (l.stop.x - p.x), y = p.y + t * (l.stop.y - p.y);
                double done = length < 1e-6 ? t : 1 - Math.hypot(l.to.x - x, l.to.y - y) / length;
                out.add(new Pose(x, y, AutoPlanner.headingAt(p, l, dh, done)));
            }
            p = l.stop;
        }
        return out;
    }
}
