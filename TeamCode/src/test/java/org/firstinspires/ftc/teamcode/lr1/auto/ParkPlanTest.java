package org.firstinspires.ftc.teamcode.lr1.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.junit.Test;

import java.util.List;

public class ParkPlanTest {
    private static final double HALF = 9.0;                       // LR1 inside the 18 in start cube
    private static final double RADIUS = HALF * Math.sqrt(2);      // any heading
    private static final double WALL = AutoField.WALL_IN;

    @Test
    public void parkedRobotIsPartlyInTheLoadingZoneAndOffTheWall() {
        for (AutoField.Slot s : AutoField.Slot.values()) {
            AutoField.Pose p = ParkPlan.park(AutoField.Alliance.RED, s);
            assertEquals(ParkPlan.PARK_HEADING_DEG, p.headingDeg, 1e-9);
            double rear = p.x - ParkPlan.REAR_IN;                 // heading 0: the rear bumper points at -x
            assertEquals(s + " LEAVE: rear off the wall", ParkPlan.PARK_WALL_GAP_IN, rear + WALL, 1e-9);
            double overlapY = Math.min(p.y + HALF, AutoField.ZONE_Y_MAX) - Math.max(p.y - HALF, AutoField.ZONE_Y_MIN);
            assertTrue(s + " PARK overlap " + overlapY, overlapY >= 4.0);
            assertTrue(s + " PARK x", rear < AutoField.ZONE_INNER_X);
        }
        AutoField.Pose a = ParkPlan.park(AutoField.Alliance.RED, AutoField.Slot.A);
        AutoField.Pose b = ParkPlan.park(AutoField.Alliance.RED, AutoField.Slot.B);
        assertTrue("both robots fit", Math.abs(a.y - b.y) >= 2 * HALF + 2.0);
    }

    /** 13 Dec: same tape marks, turned 180 deg - REAR bumper on the wall, the intake looking at the HIVE frame */
    @Test
    public void everyStartHasTheRearOnItsWallAndTheIntakeTowardTheHive() {
        for (AutoField.Start st : AutoField.Start.values()) {
            AutoField.Pose s = ParkPlan.start(AutoField.Alliance.RED, st);
            double h = Math.toRadians(s.headingDeg), c = Math.cos(h), sn = Math.sin(h);
            double rearX = s.x - ParkPlan.REAR_IN * c, rearY = s.y - ParkPlan.REAR_IN * sn;
            double onWall = st == AutoField.Start.CELL_WALL ? rearY : rearX;
            assertEquals(st + " rear bumper on the wall", -WALL, onWall, 1e-9);
            // the intake's line of sight hits the HIVE frame
            boolean seesHive = false;
            for (double d = 0; d < 2 * WALL; d += 0.5) {
                double x = s.x + d * c, y = s.y + d * sn;
                seesHive |= Math.abs(x) <= AutoField.HIVE_HALF_X_IN && Math.abs(y) <= AutoField.HIVE_HALF_Y_IN;
            }
            assertTrue(st + " intake toward the HIVE", seesHive);
        }
        // the same tape marks as before: CELL WALL straight in front of the up CELL, ALLIANCE WALL on the middle line
        assertEquals(AutoField.CELL_X, ParkPlan.start(AutoField.Alliance.RED, AutoField.Start.CELL_WALL).x, 1e-9);
        assertEquals(90.0, ParkPlan.start(AutoField.Alliance.RED, AutoField.Start.CELL_WALL).headingDeg, 1e-9);
        assertEquals(0.0, ParkPlan.start(AutoField.Alliance.RED, AutoField.Start.ALLIANCE_WALL).y, 1e-9);
        assertEquals(0.0, ParkPlan.start(AutoField.Alliance.RED, AutoField.Start.ALLIANCE_WALL).headingDeg, 1e-9);
    }

    @Test
    public void firstLegDrivesStraightForwardOffTheWall() {
        for (AutoField.Start st : AutoField.Start.values()) {
            AutoField.Pose s = ParkPlan.start(AutoField.Alliance.RED, st);
            AutoField.Pose off = ParkPlan.legs(AutoField.Alliance.RED, st, AutoField.Slot.A).get(0);
            assertEquals(st + " same heading", s.headingDeg, off.headingDeg, 1e-9);
            assertEquals(st + " distance", ParkPlan.offWallIn(st), s.distanceTo(off), 1e-9);
            assertTrue(st + " at least OFF_WALL_IN", ParkPlan.offWallIn(st) >= ParkPlan.OFF_WALL_IN - 1e-9);
            double h = Math.toRadians(s.headingDeg);
            // moved along the heading: the intake leads, away from the wall the rear was on
            assertEquals(st + " straight forward", ParkPlan.offWallIn(st),
                    (off.x - s.x) * Math.cos(h) + (off.y - s.y) * Math.sin(h), 1e-9);
        }
    }

    @Test
    public void routeStaysInTheFieldAndClearsTheHiveAndAPartnerInTheOtherSlot() {
        for (AutoField.Start st : AutoField.Start.values()) {
            for (AutoField.Slot slot : AutoField.Slot.values()) {
                List<AutoField.Pose> legs = ParkPlan.legs(AutoField.Alliance.RED, st, slot);
                assertEquals(ParkPlan.park(AutoField.Alliance.RED, slot).toString(),
                        legs.get(legs.size() - 1).toString());
                AutoField.Pose partner = ParkPlan.park(AutoField.Alliance.RED, slot.other());
                // from the off-wall point on (the start leg touches the wall by design); the last leg ends parked
                for (int i = 1; i < legs.size(); i++) {
                    AutoField.Pose a = legs.get(i - 1), b = legs.get(i);
                    for (int k = 0; k <= 50; k++) {
                        double x = a.x + (b.x - a.x) * k / 50.0, y = a.y + (b.y - a.y) * k / 50.0;
                        String at = st + " " + slot + " leg " + i + " at " + x + "," + y;
                        // turning legs: any heading; legs at one heading: the robot's half width
                        boolean fixed = a.headingDeg == b.headingDeg;
                        double r = fixed ? HALF : RADIUS;
                        // the last leg ends at the wall gap (checked above); before that the robot may turn anywhere
                        assertTrue(at + " field", (i == legs.size() - 1 || Math.abs(x) <= WALL - r)
                                && Math.abs(y) <= WALL - r);
                        assertTrue(at + " HIVE", rectGap(x, y, 0, 0, AutoField.HIVE_HALF_X_IN,
                                AutoField.HIVE_HALF_Y_IN) > r);
                        assertTrue(at + " partner", rectGap(x, y, partner.x, partner.y, HALF, HALF) > r);
                    }
                }
            }
        }
    }

    /** the LR1 footprint (CAD front / rear / width, heading turning the short way) along every leg, both alliances */
    @Test
    public void theSweptFootprintClearsWallsHiveFlowersAndThePartner() {
        for (AutoField.Alliance al : AutoField.Alliance.values()) {
            for (AutoField.Start st : AutoField.Start.values()) {
                for (AutoField.Slot slot : AutoField.Slot.values()) {
                    AutoField.Pose p = ParkPlan.start(al, st);
                    AutoField.Pose partner = ParkPlan.park(al, slot.other());
                    List<AutoField.Pose> legs = ParkPlan.legs(al, st, slot);
                    for (int i = 0; i < legs.size(); i++) {
                        AutoField.Pose q = legs.get(i);
                        String at = al + " " + st + " " + slot + " leg " + i;
                        assertNull(at, FlowerPlan.sweptProblem(p, q, i == 0 ? -0.01 : FlowerPlan.WALL_GAP_IN, null));
                        assertTrue(at + " partner", FlowerAutoTest.minGapToBox(p, q, partner) >= 1.0);
                        p = q;
                    }
                }
            }
        }
    }

    /** 13 Dec: no leg turns more than 90 deg (a 180 has no "short way": Pedro could swing into the partner) */
    @Test
    public void noLegTurnsMoreThan90Degrees() {
        for (AutoField.Start st : AutoField.Start.values()) {
            for (AutoField.Slot slot : AutoField.Slot.values()) {
                AutoField.Pose p = ParkPlan.start(AutoField.Alliance.RED, st);
                for (AutoField.Pose q : ParkPlan.legs(AutoField.Alliance.RED, st, slot)) {
                    double turn = Math.abs(Math.toDegrees(ParkPlan.shortTurnRad(Math.toRadians(p.headingDeg),
                            Math.toRadians(q.headingDeg))));
                    assertTrue(st + " " + slot + " turn " + turn, turn <= 90.0 + 1e-9);
                    p = q;
                }
            }
        }
    }

    /** the whole drive (leg time model of FlowerPlan) ends before the 28 s cut even after the longest wait */
    @Test
    public void parksBeforeTheDriveCutWithTheLongestWait() {
        for (AutoField.Start st : AutoField.Start.values()) {
            for (AutoField.Slot slot : AutoField.Slot.values()) {
                AutoField.Pose s = ParkPlan.start(AutoField.Alliance.RED, st);
                List<AutoField.Pose> legs = ParkPlan.legs(AutoField.Alliance.RED, st, slot);
                double all = FlowerPlan.legsSeconds(s, legs, LR1ParkAutoBase.PARK_SPEED);
                double off = FlowerPlan.legSeconds(s, legs.get(0), LR1ParkAutoBase.PARK_SPEED);
                double parkOnly = ParkPlan.MAX_WAIT_S + all;
                double leaveBalls = Math.max(off, ParkPlan.MAX_WAIT_S) + (all - off);
                assertTrue(st + " " + slot + " PARK " + parkOnly, parkOnly < ParkSequencer.DRIVE_CUT_S);
                assertTrue(st + " " + slot + " LEAVE BALLS " + leaveBalls, leaveBalls < ParkSequencer.DRIVE_CUT_S);
            }
        }
    }

    /** LEAVE BALLS: POLLEN touching the robot's sides at the start are never touched after the forward leg */
    @Test
    public void leaveBallsPreloadsAreNotTouchedAfterTheForwardLeg() {
        for (AutoField.Start st : AutoField.Start.values()) {
            for (AutoField.Slot slot : AutoField.Slot.values()) {
                if (st == AutoField.Start.ALLIANCE_WALL && slot == AutoField.Slot.B) {
                    continue;   // INIT warns: slot B is next to this start - balls on the FLOWER side only (below)
                }
                AutoField.Pose s = ParkPlan.start(AutoField.Alliance.RED, st);
                List<AutoField.Pose> legs = ParkPlan.legs(AutoField.Alliance.RED, st, slot);
                List<double[]> balls = FlowerAutoTest.preloads(s);
                assertNull(st + " " + slot + " forward leg", FlowerAutoTest.sweepHits(s, legs.get(0), balls, -0.01));   // touching, never pushed
                for (int i = 1; i < legs.size(); i++) {
                    String hit = FlowerAutoTest.sweepHits(legs.get(i - 1), legs.get(i), balls, 0.5);
                    assertNull(st + " " + slot + " leg " + i + ": " + hit, hit);
                }
            }
        }
        AutoField.Pose s = ParkPlan.start(AutoField.Alliance.RED, AutoField.Start.ALLIANCE_WALL);
        List<AutoField.Pose> legs = ParkPlan.legs(AutoField.Alliance.RED, AutoField.Start.ALLIANCE_WALL,
                AutoField.Slot.B);
        List<double[]> flowerSide = new java.util.ArrayList<>();
        for (double[] b : FlowerAutoTest.preloads(s)) {
            if (b[1] < s.y) {
                flowerSide.add(b);
            }
        }
        AutoField.Pose p = s;
        for (AutoField.Pose q : legs) {
            assertNull("ALLIANCE WALL B, FLOWER side", FlowerAutoTest.sweepHits(p, q, flowerSide, p == s ? -0.01 : 0.5));
            p = q;
        }
    }

    /** the FLOWER AUTO keeps its old intake-on-the-wall starts and park, exactly */
    @Test
    public void theFlowerAutoKeepsItsOwnUnchangedStartsAndPark() {
        AutoField.Pose cell = FlowerPlan.start(AutoField.Alliance.RED, AutoField.Start.CELL_WALL);
        assertEquals(AutoField.CELL_X, cell.x, 1e-9);
        assertEquals(-WALL + (240.0 + 10.5) / 25.4, cell.y, 1e-9);
        assertEquals(AutoField.FACE_AUDIENCE, cell.headingDeg, 1e-9);
        AutoField.Pose ally = FlowerPlan.start(AutoField.Alliance.RED, AutoField.Start.ALLIANCE_WALL);
        assertEquals(-WALL + (240.0 + 10.5) / 25.4, ally.x, 1e-9);
        assertEquals(AutoField.FACE_ALLIANCE_WALL, ally.headingDeg, 1e-9);
        AutoField.Pose park = FlowerPlan.park(AutoField.Alliance.RED, AutoField.Slot.A);
        assertEquals(-WALL + (240.0 + 10.5) / 25.4 + ParkPlan.PARK_WALL_GAP_IN, park.x, 1e-9);
        assertEquals(AutoField.FACE_ALLIANCE_WALL, park.headingDeg, 1e-9);
        assertTrue(FlowerPlan.startMark(AutoField.Start.CELL_WALL).contains("intake bumper ON that wall"));
        assertTrue(String.join(" ", FlowerPlan.LEAVE_BALLS_SETUP).contains("backs straight out from the wall"));
    }
    @Test
    public void blueIsRedTurnedAboutTheCentre() {
        for (AutoField.Start st : AutoField.Start.values()) {
            List<AutoField.Pose> red = ParkPlan.legs(AutoField.Alliance.RED, st, AutoField.Slot.B);
            List<AutoField.Pose> blue = ParkPlan.legs(AutoField.Alliance.BLUE, st, AutoField.Slot.B);
            for (int i = 0; i < red.size(); i++) {
                assertEquals(red.get(i).mirror().toString(), blue.get(i).toString());
            }
            assertEquals(ParkPlan.start(AutoField.Alliance.RED, st).mirror().toString(),
                    ParkPlan.start(AutoField.Alliance.BLUE, st).toString());
        }
    }

    @Test
    public void turnsTheShortWay() {
        assertEquals(-90, Math.toDegrees(ParkPlan.shortTurnRad(Math.toRadians(-90), Math.toRadians(180))), 1e-9);
        assertEquals(90, Math.toDegrees(ParkPlan.shortTurnRad(Math.toRadians(90), Math.toRadians(180))), 1e-9);
        assertEquals(-90, Math.toDegrees(ParkPlan.shortTurnRad(Math.toRadians(90), 0)), 1e-9);
    }

    // ---------------- sequencer ----------------

    private static List<AutoField.Pose> legs() {
        return ParkPlan.legs(AutoField.Alliance.RED, AutoField.Start.CELL_WALL, AutoField.Slot.A);
    }

    @Test
    public void parkOnlyWaitsThenBacksOffThenDrivesEveryLeg() {
        List<AutoField.Pose> legs = legs();
        ParkSequencer s = new ParkSequencer(legs, ParkPlan.Mode.PARK_ONLY, 5);
        assertNull(s.update(0, true, null, false));
        assertNull(s.update(4.9, true, null, false));
        assertSame(legs.get(0), s.update(5.0, true, null, false));
        assertSame(ParkSequencer.Step.OFF_WALL, s.step());
        double t = runLegs(s, legs, 5.0, 1);
        assertSame(ParkSequencer.Step.DONE, s.step());
        assertNull(s.update(t + 1, true, null, false));
    }

    @Test
    public void leaveBallsBacksOffAtOnceThenWaitsThenParks() {
        List<AutoField.Pose> legs = legs();
        ParkSequencer s = new ParkSequencer(legs, ParkPlan.Mode.LEAVE_BALLS, 15);
        assertSame(legs.get(0), s.update(0, true, null, false));
        assertNull(s.update(0.1, true, null, true));
        assertNull(s.update(2.0, true, null, false));          // back-off done -> wait
        assertSame(ParkSequencer.Step.WAIT, s.step());
        assertNull(s.update(14.9, true, null, false));
        assertSame(legs.get(1), s.update(15.0, true, null, false));
        runLegs(s, legs, 15.0, 2);
        assertSame(ParkSequencer.Step.DONE, s.step());
    }

    @Test
    public void leaveBallsWithAShortWaitDrivesOnRightAfterTheBackOff() {
        List<AutoField.Pose> legs = legs();
        ParkSequencer s = new ParkSequencer(legs, ParkPlan.Mode.LEAVE_BALLS, 0);
        assertSame(legs.get(0), s.update(0, true, null, false));
        assertSame(legs.get(1), s.update(1.0, true, null, false));
    }

    @Test
    public void unhealthyLegIsRestartedAndALatchedLossStopsForGood() {
        List<AutoField.Pose> legs = legs();
        ParkSequencer s = new ParkSequencer(legs, ParkPlan.Mode.PARK_ONLY, 0);
        assertSame(legs.get(0), s.update(0, true, null, false));
        assertNull(s.update(0.5, false, null, true));
        assertTrue(!s.legActive());
        assertSame("restarted from the real pose", legs.get(0), s.update(0.6, true, null, false));
        assertNull(s.update(0.7, false, "Pinpoint not READY", true));
        assertSame(ParkSequencer.Step.FAULT, s.step());
        assertNull(s.update(5, true, null, false));
    }

    @Test
    public void aStuckLegFaultsAndNeverSkipsAhead() {
        List<AutoField.Pose> legs = legs();
        ParkSequencer s = new ParkSequencer(legs, ParkPlan.Mode.PARK_ONLY, 0);
        s.update(0, true, null, false);
        assertNull(s.update(ParkSequencer.LEG_TIMEOUT_S - 0.1, true, null, true));
        assertNull("no next leg", s.update(ParkSequencer.LEG_TIMEOUT_S + 0.1, true, null, true));
        assertSame(ParkSequencer.Step.FAULT, s.step());
        assertTrue(s.fault(), s.fault().contains("still driving"));
        assertNull(s.update(10, true, null, false));
        assertSame(ParkSequencer.Step.FAULT, s.step());
    }

    @Test
    public void aRobotPushedOffItsLegsLineFaults() {
        AutoField.Pose start = ParkPlan.start(AutoField.Alliance.RED, AutoField.Start.CELL_WALL);
        List<AutoField.Pose> legs = ParkPlan.legs(AutoField.Alliance.RED, AutoField.Start.CELL_WALL, AutoField.Slot.A);
        ParkSequencer s = new ParkSequencer(legs, ParkPlan.Mode.PARK_ONLY, 0, start);
        assertSame(legs.get(0), s.update(0, true, null, false, start));
        AutoField.Pose mid = new AutoField.Pose((start.x + legs.get(0).x) / 2, (start.y + legs.get(0).y) / 2, 0);
        assertNull("on the line", s.update(0.5, true, null, true, mid));
        assertSame(ParkSequencer.Step.OFF_WALL, s.step());
        AutoField.Pose pushed = new AutoField.Pose(mid.x + ParkSequencer.CORRIDOR_IN + 2, mid.y, 0);
        double off = Math.hypot(pushed.x - mid.x, pushed.y - mid.y);
        assertTrue(off > ParkSequencer.CORRIDOR_IN);
        assertNull(s.update(0.6, true, null, true, pushed));
        assertSame(ParkSequencer.Step.FAULT, s.step());
        assertTrue(s.fault(), s.fault().contains("off its line"));
    }

    @Test
    public void theDriveIsCutAt28SecondsWhereverItIs() {
        List<AutoField.Pose> legs = legs();
        ParkSequencer s = new ParkSequencer(legs, ParkPlan.Mode.PARK_ONLY, ParkPlan.MAX_WAIT_S);
        assertNull(s.update(0, true, null, false));
        assertSame(legs.get(0), s.update(ParkPlan.MAX_WAIT_S, true, null, false));
        assertSame(legs.get(1), s.update(24, true, null, false));          // the back-off done at 24 s
        assertNull(s.update(ParkSequencer.DRIVE_CUT_S - 0.05, true, null, true));
        assertSame(ParkSequencer.Step.DRIVE, s.step());
        assertNull(s.update(ParkSequencer.DRIVE_CUT_S, true, null, true));
        assertSame(ParkSequencer.Step.FAULT, s.step());
        assertTrue(s.fault(), s.fault().contains("drive cut"));
        assertTrue(!s.legActive());
    }

    @Test
    public void waitIsClamped() {
        assertEquals(ParkPlan.MAX_WAIT_S, new ParkSequencer(legs(), ParkPlan.Mode.PARK_ONLY, 99).waitS(), 1e-9);
        assertEquals(0, new ParkSequencer(legs(), ParkPlan.Mode.PARK_ONLY, -3).waitS(), 1e-9);
    }

    /** each remaining leg: started, busy, then done; returns the time at the end */
    private static double runLegs(ParkSequencer s, List<AutoField.Pose> legs, double t, int nextLeg) {
        for (int i = nextLeg; i <= legs.size(); i++) {
            assertNull(s.update(t + 0.1, true, null, true));
            t += 1.0;
            AutoField.Pose p = s.update(t, true, null, false);
            if (i < legs.size()) {
                assertSame(legs.get(i), p);
            } else {
                assertNull(p);
            }
        }
        return t;
    }

    /** distance from a point to an axis-aligned rectangle (0 inside) */
    private static double rectGap(double x, double y, double cx, double cy, double hx, double hy) {
        double dx = Math.max(0, Math.abs(x - cx) - hx), dy = Math.max(0, Math.abs(y - cy) - hy);
        return Math.hypot(dx, dy);
    }

    @Test
    public void theStartIsUnconfirmedUntilTheCrewPicksItAndTheScreenShowsMarkAndIntake() {
        AutoField.Start st = null;                                 // every INIT
        assertTrue(ParkPlan.startMark(st).startsWith("NOT CONFIRMED"));
        st = ParkPlan.chooseStart(st, false, false);
        assertNull("nothing pressed: still unconfirmed", st);
        st = ParkPlan.chooseStart(st, true, true);
        assertNull("both: ambiguous, unchanged", st);
        st = ParkPlan.chooseStart(st, true, false);
        assertSame(AutoField.Start.CELL_WALL, st);
        assertTrue(ParkPlan.startMark(st), ParkPlan.startMark(st).contains("tape mark")
                && ParkPlan.startMark(st).contains("AUDIENCE wall") && ParkPlan.startMark(st).contains("REAR bumper ON")
                && ParkPlan.startMark(st).contains("INTAKE toward the HIVE"));
        st = ParkPlan.chooseStart(st, false, true);
        assertSame(AutoField.Start.ALLIANCE_WALL, st);
        assertTrue(ParkPlan.startMark(st).contains("REAR bumper ON") && ParkPlan.startMark(st).contains("INTAKE toward the HIVE"));
        assertSame("kept", AutoField.Start.ALLIANCE_WALL, ParkPlan.chooseStart(st, false, false));
    }

    @Test
    public void leaveBallsSetupSaysEachOfFourTouchesTheRobotOnOurSide() {
        String all = String.join(" ", ParkPlan.LEAVE_BALLS_SETUP);
        assertTrue(all, all.contains("all 4") && all.contains("EACH ONE TOUCHING the robot")
                && all.contains("OUR alliance side"));
        assertTrue("no 'against the wall' row", !all.contains("against the wall"));
    }

    @Test
    public void aLegNeverRestartsFromOutsideItsCorridorAfterADropout() {
        AutoField.Pose start = ParkPlan.start(AutoField.Alliance.RED, AutoField.Start.CELL_WALL);
        List<AutoField.Pose> legs = ParkPlan.legs(AutoField.Alliance.RED, AutoField.Start.CELL_WALL, AutoField.Slot.A);
        ParkSequencer s = new ParkSequencer(legs, ParkPlan.Mode.PARK_ONLY, 0, start);
        assertSame(legs.get(0), s.update(0, true, null, false, start));
        assertNull(s.update(0.2, false, null, true, null));         // dropout: the leg is dropped
        assertTrue(!s.legActive());
        AutoField.Pose off = new AutoField.Pose(start.x + ParkSequencer.CORRIDOR_IN + 3, start.y, 0);
        assertNull("no restart from outside the corridor", s.update(0.3, true, null, false, off));
        assertSame(ParkSequencer.Step.FAULT, s.step());
        assertTrue(s.fault(), s.fault().contains("off its line"));
        ParkSequencer ok = new ParkSequencer(legs, ParkPlan.Mode.PARK_ONLY, 0, start);
        ok.update(0, true, null, false, start);
        ok.update(0.2, false, null, true, null);
        assertSame("inside: restarts", legs.get(0), ok.update(0.3, true, null, false, start));
    }

    @Test
    public void theFollowerNeverRunsOnOrAfterTheCutLoop() {
        assertTrue(ParkSequencer.followerMayRun(ParkSequencer.DRIVE_CUT_S - 0.01, ParkSequencer.Step.DRIVE));
        assertTrue(!ParkSequencer.followerMayRun(ParkSequencer.DRIVE_CUT_S, ParkSequencer.Step.DRIVE));
        assertTrue(!ParkSequencer.followerMayRun(5, ParkSequencer.Step.FAULT));
    }

    @Test
    public void theDriveWriteGateRefusesFromTheCutOn() {
        assertNull(ParkSequencer.driveRefusal(ParkSequencer.DRIVE_CUT_S - 0.001));
        assertTrue(ParkSequencer.driveRefusal(ParkSequencer.DRIVE_CUT_S) != null);
        assertTrue(ParkSequencer.driveRefusal(29) != null);
    }
}
