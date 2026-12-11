package org.firstinspires.ftc.teamcode.lr1.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.fieldtour.FieldMap;
import org.firstinspires.ftc.teamcode.lr1.teleop.ScoopControl;
import org.firstinspires.ftc.teamcode.lr1.teleop.TeleOpConfig;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/** "LR1 AUTO COLLECT FLOWER + PARK": route footprint, preloads, partner, 30 s budget, and a full software sim */
public class FlowerAutoTest {
    private static final double DT = 0.02;
    private static final AutoField.Alliance[] ALL = AutoField.Alliance.values();

    @Test
    public void ourFlowerIsTheOneOnOurAllianceWall() {
        assertEquals(FieldMap.Place.FLOWER_3, FlowerPlan.flower(AutoField.Alliance.RED));
        assertEquals(FieldMap.Place.FLOWER_4, FlowerPlan.flower(AutoField.Alliance.BLUE));
        AutoField.Pose red = FlowerPlan.approach(AutoField.Alliance.RED);
        assertEquals(-FieldMap.FIELD_HALF_IN + FlowerPlan.DEPLOY_STATION_IN, red.x, 1e-9);
        assertEquals(FieldMap.Place.FLOWER_3.y, red.y, 1e-9);
        assertEquals(AutoField.FACE_ALLIANCE_WALL, red.headingDeg, 1e-9);
    }

    /** every leg of every combination: walls (the first leg may start on the start wall), whole HIVE, FLOWERs */
    @Test
    public void everyLegIsClear() {
        for (AutoField.Alliance a : ALL) {
            for (AutoField.Start s : AutoField.Start.values()) {
                AutoField.Pose p = ParkPlan.start(a, s);
                List<AutoField.Pose> legs = FlowerPlan.approachLegs(a, s);
                for (int i = 0; i < legs.size(); i++) {
                    assertNull(a + " " + s + " approach leg " + i, FlowerPlan.sweptProblem(p, legs.get(i),
                            i == 0 ? -0.01 : FlowerPlan.WALL_GAP_IN, i == legs.size() - 1 ? FlowerPlan.flower(a) : null));
                    p = legs.get(i);
                }
            }
            for (AutoField.Slot slot : AutoField.Slot.values()) {
                AutoField.Pose p = FlowerPlan.approach(a);
                for (AutoField.Pose q : FlowerPlan.parkLegs(a, slot)) {
                    assertNull(a + " " + slot + " park leg to " + q, FlowerPlan.sweptProblem(p, q,
                            FlowerPlan.WALL_GAP_IN, FlowerPlan.flower(a)));
                    p = q;
                }
            }
        }
    }

    /** LEAVE BALLS preloads (touching a robot side at the start) are never touched after the straight back-off */
    @Test
    public void theRouteNeverTouchesTheLeftPreloads() {
        for (AutoField.Alliance a : ALL) {
            for (AutoField.Start s : AutoField.Start.values()) {
                AutoField.Pose st = ParkPlan.start(a, s);
                List<double[]> balls = preloads(st);
                List<AutoField.Pose> legs = FlowerPlan.approachLegs(a, s);
                AutoField.Pose p = legs.get(0);
                List<AutoField.Pose> route = new ArrayList<>(legs.subList(1, legs.size()));
                List<AutoField.Pose> wiggle = new ArrayList<>();
                for (double[] tg : FlowerCollect.targets()) {
                    wiggle.add(FlowerPlan.offset(FlowerPlan.approach(a), tg[0], tg[1]));
                }
                route.addAll(wiggle);
                route.addAll(FlowerPlan.parkLegs(a, AutoField.Slot.A));
                for (AutoField.Pose q : route) {
                    String hit = sweepHits(p, q, balls, 0.5);
                    assertNull(a + " " + s + " to " + q + ": " + hit, hit);
                    p = q;
                }
            }
        }
    }

    /** a partner robot waiting on the ALLIANCE-wall start while we use the CELL-wall start: >= 1 in all the way */
    @Test
    public void aPartnerOnTheAllianceWallStartIsKeptClear() {
        for (AutoField.Alliance a : ALL) {
            AutoField.Pose partner = ParkPlan.start(a, AutoField.Start.ALLIANCE_WALL);
            AutoField.Pose p = ParkPlan.start(a, AutoField.Start.CELL_WALL);
            List<AutoField.Pose> route = new ArrayList<>(FlowerPlan.approachLegs(a, AutoField.Start.CELL_WALL));
            for (double[] tg : FlowerCollect.targets()) {
                route.add(FlowerPlan.offset(FlowerPlan.approach(a), tg[0], tg[1]));
            }
            for (AutoField.Pose q : route) {
                assertTrue(a + " to " + q, minGapToBox(p, q, partner) >= 1.0);
                p = q;
            }
        }
    }

    @Test
    public void theAutoFitsIn30sWithEveryChoice() {
        for (AutoField.Start s : AutoField.Start.values()) {
            for (AutoField.Slot slot : AutoField.Slot.values()) {
                double w = FlowerPlan.maxWait(s, slot);
                assertTrue(s + " " + slot, FlowerPlan.totalSeconds(AutoField.Alliance.RED, s, slot, 0)
                        <= FlowerPlan.PARK_BY_S);
                assertTrue(s + " " + slot + " max wait " + w, w >= 0
                        && FlowerPlan.totalSeconds(AutoField.Alliance.RED, s, slot, w) <= FlowerPlan.PARK_BY_S);
                assertTrue(FlowerPlan.totalSeconds(AutoField.Alliance.RED, s, slot, w + 1) > FlowerPlan.PARK_BY_S
                        || w == ParkPlan.MAX_WAIT_S);
            }
        }
    }

    @Test
    public void theWrappersAreShownAndPreselectTheirTeleOp() {
        assertFalse(LR1CollectFlowerParkRed.class.isAnnotationPresent(Disabled.class));
        assertFalse(LR1CollectFlowerParkBlue.class.isAnnotationPresent(Disabled.class));
        Autonomous r = LR1CollectFlowerParkRed.class.getAnnotation(Autonomous.class);
        Autonomous b = LR1CollectFlowerParkBlue.class.getAnnotation(Autonomous.class);
        assertEquals("LR1 AUTO COLLECT FLOWER + PARK RED", r.name());
        assertEquals("LR1 AUTO COLLECT FLOWER + PARK BLUE", b.name());
        assertEquals("LR1 TeleOp RED", r.preselectTeleOp());
        assertEquals("LR1 TeleOp BLUE", b.preselectTeleOp());
        assertEquals("LR1", r.group());
    }

    // ---------------- full software sim of the AUTO (FlowerAutoSequencer + kinematic robot) ----------------

    static final class Sim {
        final FlowerAutoSequencer seq;
        final FlowerSim robot;
        final FlowerCollect.Motion motion = new FlowerCollect.Motion();
        final AutoField.Alliance a;
        final List<String> problems = new ArrayList<>();
        double t = 0, collectOn = 0, doneAt = Double.NaN;
        int deploys = 0, stows = 0, pwmOffs = 0;
        boolean startStow = false;
        /** 11 Dec: the collect states seen, the deploy time, a lateral Pedro error on the last approach leg */
        final java.util.List<FlowerCollect.State> states = new ArrayList<>();
        double deployCmdT = Double.NaN, lastLegShift = 0, creepPast = 0, maxAlong = -1e9;
        /** 11 Dec: the collector running during PARK (s) and the last time it ran */
        double parkFeedS = 0, lastFeedT = Double.NaN;
        boolean pedroOn = true, lostFrom = false;
        double loseAt = Double.NaN, loseUntil = Double.POSITIVE_INFINITY;
        /** after the dropout the localizer reports this instead of the real pose (a rebooted Pinpoint) */
        AutoField.Pose returnsAs;
        /** after the dropout the localizer reports the real pose shifted by {dx, dy, dh} (a small genuine error) */
        double[] returnShift;
        AutoField.Pose poseAt28;

        Sim(AutoField.Alliance a, AutoField.Start s, AutoField.Slot slot, double wait) {
            this.a = a;
            seq = new FlowerAutoSequencer(a, s, slot, wait, new TeleOpConfig());
            robot = new FlowerSim(ParkPlan.start(a, s));
            // the FLOWER's stop face meets the scoop 0.3 in before the planned contact
            robot.blockFrom = FlowerPlan.approach(a);
            robot.blockDirDeg = FlowerPlan.approach(a).headingDeg;
            robot.blockMax = FlowerPlan.APPROACH_TO_CONTACT_IN - 0.3;
        }

        void run(double maxS) {
            while (t < maxS) {
                boolean healthy = Double.isNaN(loseAt) || t < loseAt || t >= loseUntil;
                if (pedroOn && creepPast > 0 && !Double.isNaN(deployCmdT) && robot.busy()) {
                    // review 1 replay: Pedro keeps creeping on past the station after the early deploy
                    double hs = Math.toRadians(FlowerPlan.approach(a).headingDeg);
                    robot.x += creepPast * DT * Math.cos(hs);
                    robot.y += creepPast * DT * Math.sin(hs);
                } else if (pedroOn) {
                    robot.stepLeg(DT);
                }
                if (seq.collect().early() && seq.collect().active()) {
                    maxAlong = Math.max(maxAlong, FlowerCollect.along(FlowerPlan.approach(a), robot.pose()));
                }
                AutoField.Pose here = !healthy ? null
                        : returnsAs != null && !Double.isNaN(loseAt) && t >= loseUntil ? returnsAs
                        : returnShift != null && !Double.isNaN(loseAt) && t >= loseUntil
                        ? new AutoField.Pose(robot.x + returnShift[0], robot.y + returnShift[1], robot.hDeg + returnShift[2])
                        : robot.pose();
                if (poseAt28 == null && t >= ParkSequencer.DRIVE_CUT_S) {
                    poseAt28 = robot.pose();
                }
                motion.update(t, here);
                FlowerAutoSequencer.Out o = seq.update(t, healthy ? null : "Pinpoint not READY", robot.busy(), here, motion.still(),
                        false, false, 0);
                if (o.stopPedro) {
                    robot.stopLeg();
                }
                if (o.follow != null) {
                    AutoField.Pose to = o.follow;
                    AutoField.Pose sta = FlowerPlan.approach(a);
                    double hs = Math.toRadians(sta.headingDeg);
                    double latTo = -(to.x - sta.x) * Math.sin(hs) + (to.y - sta.y) * Math.cos(hs);
                    if (lastLegShift != 0 && Math.abs(latTo) < 1e-6 && Math.abs(to.headingDeg - sta.headingDeg) < 1e-6) {
                        double hh = Math.toRadians(to.headingDeg);  // Pedro misses the station line sideways
                        to = new AutoField.Pose(to.x - lastLegShift * Math.sin(hh), to.y + lastLegShift * Math.cos(hh),
                                to.headingDeg);
                    }
                    robot.follow(to, 0.65 * FlowerPlan.DRIVE_SPEED * FlowerPlan.V_FORWARD_IN_S);
                }
                pedroOn = o.pedroDrives;
                if (!o.pedroDrives) {
                    robot.stopLeg();
                    if (o.drive != null && ParkSequencer.driveRefusal(t) == null) {
                        robot.drive(o.drive, DT);
                    }
                }
                FlowerCollect.State cs = seq.collect().state();
                if (states.isEmpty() || states.get(states.size() - 1) != cs) {
                    states.add(cs);
                }
                // 11 Dec: while the scoop swings down it never gets more than EARLY_MAX_ALONG_IN past the station
                if (!Double.isNaN(deployCmdT) && t - deployCmdT <= org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.SCOOP_MOVE_S
                        && FlowerCollect.along(FlowerPlan.approach(a), robot.pose())
                        > FlowerPlan.EARLY_MAX_ALONG_IN + 1e-6) {
                    problems.add(t + ": scoop swinging " + FlowerCollect.along(FlowerPlan.approach(a), robot.pose())
                            + " in past the station");
                }
                if (o.scoop == ScoopControl.Cmd.DEPLOY) {
                    deployCmdT = t;
                    deploys++;
                } else if (o.scoop == ScoopControl.Cmd.STOW && t < 1e-9) {
                    startStow = true;                        // review 1: scoop UP at PLAY
                } else if (o.scoop == ScoopControl.Cmd.STOW) {
                    stows++;
                    if (FlowerCollect.along(FlowerPlan.approach(a), robot.pose())
                            > FlowerPlan.APPROACH_TO_CONTACT_IN - FlowerCollect.STOW_CLEAR_IN + 1e-6) {
                        problems.add(t + ": STOW near the FLOWER");
                    }
                } else if (o.scoop == ScoopControl.Cmd.PWM_OFF) {
                    pwmOffs++;
                }
                if (t < FlowerCollect.STOW_WAIT_S - 1e-9 && (o.follow != null || o.pedroDrives
                        || (o.drive != null && FlowerCollectTest.maxAbs(o.drive) > 0))) {
                    problems.add(t + ": drives before the scoop is up");
                }
                if (o.rollers > 0) {
                    collectOn += DT;
                    lastFeedT = t;
                    if (seq.phase() == FlowerAutoSequencer.Phase.PARK) {
                        parkFeedS += DT;
                    }
                }
                if (o.rollers > 0 && seq.phase() == FlowerAutoSequencer.Phase.FAULT) {
                    problems.add(t + ": collector on in FAULT");
                }
                if (o.rollers > 0 && t >= ParkSequencer.DRIVE_CUT_S) {
                    problems.add(t + ": collector on after the 28 s cut");
                }
                if (o.indexer > FlowerCollect.STORE_POWER + 1e-9 || o.indexer < 0) {
                    problems.add(t + ": indexer " + o.indexer);
                }
                AutoField.Pose p = robot.pose();
                // every real pose, with the exec slack the PARK AUTO / tour allow (1 in less gap)
                String pr = FlowerPlan.problem(p.x, p.y, p.headingDeg, FlowerPlan.WALL_GAP_IN - 1.0 - 0.01,
                        FlowerPlan.HIVE_GAP_IN - 1.0, FlowerPlan.FLOWER_GAP_IN - 1.0, FlowerPlan.flower(a));
                boolean nearStart = t < 1.0;                 // the start pose touches the wall
                if (pr != null && !(nearStart && pr.contains("wall"))) {
                    problems.add(String.format("%.2f s %s: %s", t, p, pr));
                }
                if (Double.isNaN(doneAt) && (seq.phase() == FlowerAutoSequencer.Phase.DONE
                        || seq.phase() == FlowerAutoSequencer.Phase.NO_PARK
                        || seq.phase() == FlowerAutoSequencer.Phase.FAULT)) {
                    doneAt = t;
                }
                t += DT;
            }
        }
    }

    @Test
    public void fullSimCollectsAndParksBeforeTheDriveCutForEveryChoice() {
        for (AutoField.Alliance a : ALL) {
            for (AutoField.Start s : AutoField.Start.values()) {
                for (AutoField.Slot slot : AutoField.Slot.values()) {
                    for (double wait : new double[]{0, FlowerPlan.maxWait(s, slot)}) {
                        Sim sim = new Sim(a, s, slot, wait);
                        sim.run(30);
                        String id = a + " " + s + " " + slot + " wait " + wait;
                        assertEquals(id + " " + sim.seq.fault(), FlowerAutoSequencer.Phase.DONE, sim.seq.phase());
                        assertTrue(id + " done at " + sim.doneAt, sim.doneAt < ParkSequencer.DRIVE_CUT_S);
                        assertTrue(id + " " + sim.problems, sim.problems.isEmpty());
                        assertEquals(id, 1, sim.deploys);
                        assertEquals(id, 1, sim.stows);
                        assertTrue(id, sim.startStow);
                        assertTrue(id + " collected " + sim.collectOn, sim.collectOn > 1.5);
                        assertTrue(id + " parked at " + sim.robot.pose(),
                                sim.robot.pose().distanceTo(ParkPlan.park(a, slot)) < 1.0);
                        assertTrue(id, sim.seq.note().startsWith("collect: wiggle done"));
                    }
                }
            }
        }
    }

    @Test
    public void aLateArrivalSkipsTheCollect() {
        Sim sim = new Sim(AutoField.Alliance.RED, AutoField.Start.CELL_WALL, AutoField.Slot.A, 20);
        sim.run(30);
        assertEquals(0, sim.deploys);
        assertTrue(sim.seq.note(), sim.seq.note().startsWith("collect SKIPPED"));
        assertEquals(0, sim.collectOn, 0);
    }

    /** review 1 (Opus): a localization loss ON the FLOWER = FAULT, scoop left down limp, never stowed there, no drive */
    @Test
    public void aLocalizationLossAtTheFlowerLeavesTheScoopLimpAndNeverDrivesAgain() {
        Sim sim = new Sim(AutoField.Alliance.RED, AutoField.Start.CELL_WALL, AutoField.Slot.A, 0);
        while (sim.seq.collect().state() != FlowerCollect.State.DWELL && sim.t < 20) {
            sim.run(sim.t + DT / 2);
        }
        sim.loseAt = sim.t;
        AutoField.Pose at = sim.robot.pose();
        int pwmBefore = sim.pwmOffs;
        sim.run(sim.t + 10);
        assertEquals(FlowerAutoSequencer.Phase.FAULT, sim.seq.phase());
        assertEquals(0, sim.stows);
        assertTrue(sim.seq.collect().clearWait());
        assertTrue(sim.pwmOffs > pwmBefore);                 // limp
        assertTrue(sim.seq.step(), sim.seq.step().contains("SCOOP DOWN (limp)"));
        assertTrue(sim.robot.pose().distanceTo(at) < 0.01);
    }

    /** review 2 + 5: a short Pinpoint dropout at the FLOWER is recoverable: controlled back-off + stow, then it stays
     *  (review 5: never parks on a pose that came back after a dropout) - also with a 3.8 in biased return */
    @Test
    public void aShortDropoutAtTheFlowerBacksOffStowsAndDoesNotPark() {
        for (double[] k : new double[][]{{0.15, 0}, {0.6, 0}, {1.5, 0}, {0.15, 3.8}, {0.15, -3.8}}) {
            double lossS = k[0];
            Sim sim = new Sim(AutoField.Alliance.RED, AutoField.Start.CELL_WALL, AutoField.Slot.A, 0);
            while (sim.seq.collect().state() != FlowerCollect.State.WIGGLE_IN && sim.t < 20) {
                sim.run(sim.t + DT / 2);
            }
            sim.loseAt = sim.t;
            sim.loseUntil = sim.t + lossS;
            if (k[1] != 0) {
                sim.returnShift = new double[]{k[1], 0, 0};       // a biased return (still inside the 4 in cap)
            }
            AutoField.Pose at = sim.robot.pose();
            while (sim.t < sim.loseUntil) {
                sim.run(sim.t + DT / 2);
                assertTrue("no drive while the pose is missing", sim.robot.pose().distanceTo(at) < 1e-9);
            }
            sim.run(30);
            String id = "loss " + lossS + " shift " + k[1];
            assertEquals(id + " " + sim.seq.fault(), FlowerAutoSequencer.Phase.NO_PARK, sim.seq.phase());
            assertTrue(id, sim.seq.note().startsWith("no park: pose uncertain after dropout"));
            assertTrue(id + " " + sim.problems, sim.problems.isEmpty());   // incl. walls / FLOWER / stow clearance
            assertEquals(id, 1, sim.stows);
            assertTrue(id + " " + sim.robot.pose(), sim.robot.pose().distanceTo(FlowerPlan.approach(
                    AutoField.Alliance.RED)) < 2 * FlowerCollect.JUMP_MAX_IN + 1.0);   // near the station, no park
            assertTrue(sim.seq.hadDropout());
            assertNull(sim.seq.localizationLost());
        }
    }

    /** review 3: a Pinpoint that comes back REBOOTED (Pedro 0, 0, 0) after a dropout at the FLOWER: hard fault, limp */
    @Test
    public void aRebootedPinpointPoseIsRejectedAndTheRobotNeverDrivesAgain() {
        Sim sim = new Sim(AutoField.Alliance.RED, AutoField.Start.CELL_WALL, AutoField.Slot.A, 0);
        while (sim.seq.collect().state() != FlowerCollect.State.WIGGLE_IN && sim.t < 20) {
            sim.run(sim.t + DT / 2);
        }
        sim.loseAt = sim.t;
        sim.loseUntil = sim.t + 0.5;
        sim.returnsAs = new AutoField.Pose(-72, -72, 0);    // Pedro (0, 0, 0) in the AutoField frame
        AutoField.Pose at = sim.robot.pose();
        sim.run(30);
        assertEquals(FlowerAutoSequencer.Phase.FAULT, sim.seq.phase());
        assertTrue(sim.seq.localizationLost(), sim.seq.localizationLost().startsWith("POSE JUMP"));
        assertTrue(sim.robot.pose().distanceTo(at) < 1e-9);  // never drove on the garbage pose
        assertEquals(0, sim.stows);
        assertTrue(sim.seq.collect().clearWait());
        assertTrue(sim.problems.toString(), sim.problems.isEmpty());

        Sim ok = new Sim(AutoField.Alliance.RED, AutoField.Start.CELL_WALL, AutoField.Slot.A, 0);   // a true return
        while (ok.seq.collect().state() != FlowerCollect.State.WIGGLE_IN && ok.t < 20) {
            ok.run(ok.t + DT / 2);
        }
        ok.loseAt = ok.t;
        ok.loseUntil = ok.t + 0.5;
        ok.returnsAs = new AutoField.Pose(ok.robot.x + 1.0, ok.robot.y, ok.robot.hDeg + 3);   // within the envelope
        ok.run(ok.t + 0.6);
        assertTrue(ok.seq.collect().poseFault() == null);
    }

    /** review 4: a ~2 s Pinpoint reboot to the Pedro origin is rejected on every alliance / start / slot; a genuine
     *  small return after the same gap is accepted and the robot parks */
    @Test
    public void aNear2sRebootIsRejectedEverywhereAndASmallReturnIsAccepted() {
        for (AutoField.Alliance a : ALL) {
            for (AutoField.Start s : AutoField.Start.values()) {
                for (AutoField.Slot slot : AutoField.Slot.values()) {
                    for (boolean reboot : new boolean[]{true, false}) {
                        Sim sim = new Sim(a, s, slot, 0);
                        while (sim.seq.collect().state() != FlowerCollect.State.WIGGLE_IN && sim.t < 20) {
                            sim.run(sim.t + DT / 2);
                        }
                        sim.loseAt = sim.t;
                        sim.loseUntil = sim.t + 1.9;
                        if (reboot) {
                            sim.returnsAs = new AutoField.Pose(-72, -72, 0);   // Pedro (0, 0, 0)
                        } else {
                            sim.returnShift = new double[]{2.0, -1.5, 5.0};    // 2.5 in / 5 deg: coast + error
                        }
                        AutoField.Pose at = sim.robot.pose();
                        sim.run(30);
                        String id = a + " " + s + " " + slot + (reboot ? " reboot" : " small");
                        assertTrue(id + " " + sim.problems, sim.problems.isEmpty());
                        if (reboot) {
                            assertEquals(id, FlowerAutoSequencer.Phase.FAULT, sim.seq.phase());
                            assertTrue(id, sim.seq.localizationLost().startsWith("POSE JUMP"));
                            assertTrue(id, sim.robot.pose().distanceTo(at) < 1e-9);
                            assertEquals(id, 0, sim.stows);
                        } else {
                            assertNull(id, sim.seq.collect().poseFault());
                            assertEquals(id + " " + sim.seq.fault(), FlowerAutoSequencer.Phase.NO_PARK, sim.seq.phase());
                            assertTrue(id + " done at " + sim.doneAt, sim.doneAt < ParkSequencer.DRIVE_CUT_S);
                            assertEquals(id, 1, sim.stows);
                        }
                    }
                }
            }
        }
    }

    /** review 3: an outage late in the collect never pushes the park past the cut - parked in time, or limp and put */
    @Test
    public void aLateOutageNeverDrivesPastTheCut() {
        for (AutoField.Slot slot : AutoField.Slot.values()) {
            for (double lossS : new double[]{0.6, 1.0, 1.5, 1.9}) {
                Sim sim = new Sim(AutoField.Alliance.RED, AutoField.Start.CELL_WALL, slot,
                        FlowerPlan.maxWait(AutoField.Start.CELL_WALL, slot));
                while (sim.seq.collect().state() != FlowerCollect.State.DWELL && sim.t < 25) {
                    sim.run(sim.t + DT / 2);
                }
                sim.loseAt = sim.t;
                sim.loseUntil = sim.t + lossS;
                AutoField.Pose at = sim.robot.pose();
                sim.run(30);
                String id = slot + " loss " + lossS + " " + sim.seq.collect().fault();
                if (sim.seq.phase() == FlowerAutoSequencer.Phase.DONE) {
                    assertTrue(id + " done at " + sim.doneAt, sim.doneAt < ParkSequencer.DRIVE_CUT_S);
                } else if (sim.seq.phase() == FlowerAutoSequencer.Phase.NO_PARK) {
                    assertEquals(id, 1, sim.stows);                  // backed off + stowed, stays (no park)
                } else {
                    assertTrue(id, sim.seq.collect().clearWait());   // limp, robot put, never stowed at the FLOWER
                    assertTrue(id, sim.robot.pose().distanceTo(at) < 1e-9);
                    assertEquals(id, 0, sim.stows);
                }
                assertTrue(id, sim.robot.pose().distanceTo(sim.poseAt28) < 1e-9);   // nothing moves after the cut
                assertTrue(id + " " + sim.problems, sim.problems.isEmpty());
            }
        }
    }

    @Test
    public void aDropoutOnAPedroLegIsStillLatchedAt100ms() {
        Sim sim = new Sim(AutoField.Alliance.RED, AutoField.Start.CELL_WALL, AutoField.Slot.A, 0);
        sim.run(2.0);
        assertEquals(FlowerAutoSequencer.Phase.APPROACH, sim.seq.phase());
        sim.loseAt = sim.t;
        sim.loseUntil = sim.t + 0.15;
        sim.run(10);
        assertEquals(FlowerAutoSequencer.Phase.FAULT, sim.seq.phase());
        assertEquals("Pinpoint not READY", sim.seq.localizationLost());
        assertEquals(0, sim.deploys);
    }

    /** review 1 (GPT): the scoop is commanded UP on the first loop after PLAY and nothing drives during its swing */
    @Test
    public void theScoopGoesUpAtPlayBeforeAnyDrive() {
        FlowerAutoSequencer seq = new FlowerAutoSequencer(AutoField.Alliance.RED, AutoField.Start.CELL_WALL,
                AutoField.Slot.A, 0, new TeleOpConfig());
        AutoField.Pose st = ParkPlan.start(AutoField.Alliance.RED, AutoField.Start.CELL_WALL);
        FlowerAutoSequencer.Out o = seq.update(0, null, false, st, true, false, false, 0);
        assertEquals(ScoopControl.Cmd.STOW, o.scoop);
        assertFalse(o.pedroDrives);
        double t = DT;
        for (; t < FlowerCollect.STOW_WAIT_S - 1e-9; t += DT) {
            o = seq.update(t, null, false, st, true, false, false, 0);
            assertNull(o.follow);
            assertFalse(o.pedroDrives);
            assertEquals(ScoopControl.Cmd.NONE, o.scoop);
        }
        o = seq.update(t, null, false, st, true, false, false, 0);
        assertTrue(o.follow != null && o.pedroDrives);       // then the back-off starts
        Sim sim = new Sim(AutoField.Alliance.RED, AutoField.Start.CELL_WALL, AutoField.Slot.A, 0);
        sim.run(2);
        assertTrue(sim.startStow);
        assertTrue(sim.problems.toString(), sim.problems.isEmpty());
    }

    // ---------------- 11 Dec: early deploy (the scoop DOWN during the last approach leg) ----------------

    /** every pose the early-deploy window allows on the last approach leg (+ 1 in of overshoot, +-lateral, +-heading) */
    static List<AutoField.Pose> earlyWindow(AutoField.Alliance a, AutoField.Start s) {
        List<AutoField.Pose> legs = FlowerPlan.approachLegs(a, s);
        AutoField.Pose st = FlowerPlan.approach(a);
        AutoField.Pose from = legs.size() > 1 ? legs.get(legs.size() - 2) : ParkPlan.start(a, s);
        List<AutoField.Pose> out = new ArrayList<>();
        int n = 200;
        for (int k = 0; k <= n; k++) {
            double u = (double) k / n;
            AutoField.Pose p = new AutoField.Pose(from.x + (st.x - from.x) * u, from.y + (st.y - from.y) * u,
                    from.headingDeg + (FlowerPlan.endHeadingDeg(from.headingDeg, st.headingDeg) - from.headingDeg) * u);
            if (p.distanceTo(st) <= FlowerPlan.DEPLOY_EARLY_IN && FlowerCollect.along(st, p)
                    <= FlowerPlan.EARLY_MAX_ALONG_IN) {
                out.add(p);
            }
        }
        for (double over = 0; over <= FlowerPlan.EARLY_MAX_ALONG_IN + 1e-9; over += 0.25) {
            out.add(FlowerPlan.offset(st, over, 0));
        }
        List<AutoField.Pose> all = new ArrayList<>();
        for (AutoField.Pose p : out) {
            for (double lat : new double[]{-FlowerPlan.EARLY_MAX_LATERAL_IN, 0, FlowerPlan.EARLY_MAX_LATERAL_IN}) {
                for (double dh : new double[]{-FlowerPlan.EARLY_HEADING_DEG, 0, FlowerPlan.EARLY_HEADING_DEG}) {
                    double h = Math.toRadians(st.headingDeg);
                    all.add(new AutoField.Pose(p.x - lat * Math.sin(h), p.y + lat * Math.cos(h), p.headingDeg + dh));
                }
            }
        }
        return all;
    }

    /** the robot with the scoop DOWN (a box of the robot's width to SCOOP_LAND_REACH_IN) anywhere in the window: clear
     *  of the walls / HIVE / every FLOWER (our own by OWN_FLOWER_GAP_IN: the scoop never reaches it before the creep),
     *  the LEAVE BALLS preloads and a partner on the ALLIANCE-wall start - every alliance / start / slot */
    @Test
    public void theScoopDownInTheEarlyWindowIsClearOfEverything() {
        double reach = FlowerPlan.SCOOP_LAND_REACH_IN;
        assertTrue("reach " + reach, reach > FlowerPlan.FRONT_IN + 5);
        for (AutoField.Alliance a : ALL) {
            for (AutoField.Start s : AutoField.Start.values()) {
                for (AutoField.Slot slot : AutoField.Slot.values()) {
                    List<AutoField.Pose> window = earlyWindow(a, s);
                    assertTrue(a + " " + s, window.size() > 9);
                    List<double[]> balls = preloads(ParkPlan.start(a, s));
                    AutoField.Pose partner = ParkPlan.start(a, AutoField.Start.ALLIANCE_WALL);
                    double ph = Math.toRadians(partner.headingDeg);
                    for (AutoField.Pose p : window) {
                        String id = a + " " + s + " " + slot + " " + p;
                        assertNull(id, FlowerPlan.problem(p.x, p.y, p.headingDeg, reach, FlowerPlan.WALL_GAP_IN,
                                FlowerPlan.HIVE_GAP_IN, FlowerPlan.FLOWER_GAP_IN, FlowerPlan.flower(a)));
                        double h = Math.toRadians(p.headingDeg), c = Math.cos(h), sn = Math.sin(h);
                        for (double[] b : balls) {
                            assertTrue(id + " ball", FlowerPlan.distanceToBody(p.x, p.y, c, sn, b[0], b[1], reach)
                                    >= FlowerPlan.POLLEN_R_IN + 0.5);
                        }
                        if (s == AutoField.Start.CELL_WALL) {        // the partner may wait on the ALLIANCE-wall start
                            for (double[] q : outline(partner.x, partner.y, Math.cos(ph), Math.sin(ph))) {
                                assertTrue(id + " partner", FlowerPlan.distanceToBody(p.x, p.y, c, sn, q[0], q[1],
                                        reach) >= 1.0);
                            }
                        }
                    }
                }
            }
        }
    }

    @Test
    public void theEarlyWindowRule() {
        AutoField.Pose st = FlowerPlan.approach(AutoField.Alliance.RED);
        AutoField.Pose sixBack = FlowerPlan.offset(st, -5, 0);
        assertNull(FlowerPlan.earlyRefusal(st, sixBack, 20, 20));
        assertEquals("not within 6 in", FlowerPlan.earlyRefusal(st, FlowerPlan.offset(st, -7, 0), 10, 10));
        assertEquals("heading", FlowerPlan.earlyRefusal(st, FlowerPlan.offset(sixBack, 0, 3), 10, 10));
        double h = Math.toRadians(st.headingDeg);
        assertEquals("off the station line", FlowerPlan.earlyRefusal(st,
                new AutoField.Pose(sixBack.x - 1.5 * Math.sin(h), sixBack.y + 1.5 * Math.cos(h), st.headingDeg), 10, 10));
        assertEquals("too fast / speed unknown", FlowerPlan.earlyRefusal(st, sixBack, 30, 30));
        assertEquals("too fast / speed unknown", FlowerPlan.earlyRefusal(st, sixBack, Double.NaN, 0));
        assertEquals("would overshoot the station", FlowerPlan.earlyRefusal(st, FlowerPlan.offset(st, -2, 0), 25, 25));
        assertNull(FlowerPlan.earlyRefusal(st, FlowerPlan.offset(st, 0.8, 0), 10, -10));   // backing in (CELL WALL)
        assertEquals("would overshoot the station", FlowerPlan.earlyRefusal(st, FlowerPlan.offset(st, 1.5, 0), 5, -5));
    }

    /** ALLIANCE WALL: the scoop goes down on the last leg, no SETTLE / no stop-and-deploy, and it is faster */
    @Test
    public void theEarlyDeploySkipsTheStopAndSavesTime() {
        for (AutoField.Alliance a : ALL) {
            for (AutoField.Start s : AutoField.Start.values()) {
                FlowerAutoSequencer.EARLY_DEPLOY = false;
                Sim off = new Sim(a, s, AutoField.Slot.A, 0);
                off.run(30);
                FlowerAutoSequencer.EARLY_DEPLOY = true;
                Sim on = new Sim(a, s, AutoField.Slot.A, 0);
                on.run(30);
                String id = a + " " + s;
                assertEquals(id, FlowerAutoSequencer.Phase.DONE, on.seq.phase());
                assertTrue(id + " " + on.problems, on.problems.isEmpty());
                assertTrue(id + " early at " + on.seq.earlyAt(), !Double.isNaN(on.seq.earlyAt()));
                assertTrue(id + " " + on.states, on.states.contains(FlowerCollect.State.EARLY)
                        && !on.states.contains(FlowerCollect.State.SETTLE));
                assertFalse(id + " " + off.states, off.states.contains(FlowerCollect.State.EARLY));
                assertFalse(off.seq.collect().early());
                assertTrue(on.seq.collect().early());
                assertEquals(id, 1, on.deploys);
                assertEquals(id, 1, on.stows);
                double saved = off.doneAt - on.doneAt;
                assertTrue(id + " saved " + saved, saved >= (s == AutoField.Start.ALLIANCE_WALL ? 0.3 : 0.05));
            }
        }
    }

    /** a misaligned arrival (Pedro 3 in off the station line) or a late one: no early deploy - stop + settle + deploy */
    @Test
    public void aMisalignedOrLateArrivalFallsBackToStopAndDeploy() {
        Sim sim = new Sim(AutoField.Alliance.RED, AutoField.Start.ALLIANCE_WALL, AutoField.Slot.A, 0);
        sim.lastLegShift = 3.0;
        sim.run(30);
        assertTrue(Double.isNaN(sim.seq.earlyAt()));
        assertEquals("off the station line", sim.seq.earlyNote());
        assertFalse(sim.states.toString(), sim.states.contains(FlowerCollect.State.EARLY));
        assertFalse(sim.seq.collect().early());
        assertEquals(1, sim.deploys);                        // deployed after the stop, as before
        assertEquals(FlowerAutoSequencer.Phase.DONE, sim.seq.phase());
        assertTrue(sim.problems.toString(), sim.problems.isEmpty());

        Sim late = new Sim(AutoField.Alliance.RED, AutoField.Start.ALLIANCE_WALL, AutoField.Slot.A, 20);
        late.run(30);
        assertTrue(Double.isNaN(late.seq.earlyAt()));
        assertEquals(0, late.deploys);
    }

    /** a localization loss while the scoop swings down during the leg: Pedro stops, the scoop stays down limp, never
     *  stowed near the FLOWER, never drives again */
    @Test
    public void aFaultMidSwingStopsPedroAndLeavesTheScoopLimp() {
        Sim sim = new Sim(AutoField.Alliance.RED, AutoField.Start.ALLIANCE_WALL, AutoField.Slot.A, 0);
        while (sim.seq.collect().state() != FlowerCollect.State.EARLY && sim.t < 20) {
            sim.run(sim.t + DT / 2);
        }
        assertEquals(FlowerCollect.State.EARLY, sim.seq.collect().state());
        sim.run(sim.t + 0.1);                                // mid-swing
        sim.loseAt = sim.t;
        sim.run(sim.t + 0.2);                                // latched at 0.1 s
        assertEquals(FlowerAutoSequencer.Phase.FAULT, sim.seq.phase());
        assertFalse(sim.robot.busy());                       // Pedro stopped
        AutoField.Pose at = sim.robot.pose();
        int pwm = sim.pwmOffs;
        sim.run(30);
        assertTrue(sim.seq.collect().clearWait());
        assertEquals(0, sim.stows);
        assertTrue(sim.pwmOffs > pwm || pwm > 0);
        assertTrue(sim.robot.pose().distanceTo(at) < 1e-9);
        assertTrue(sim.problems.toString(), sim.problems.isEmpty());
    }

    /** review 1 (GPT): Pedro creeping on past the station after the early deploy (2-15 in/s): stopped at once, never
     *  more than 1 in past the station, the scoop left DOWN limp, never stowed, no drive afterwards */
    @Test
    public void aGradualOvershootAfterTheEarlyDeployStopsPedroAndLeavesTheScoopLimp() {
        for (double v : new double[]{2, 5, 10, 15}) {
            Sim sim = new Sim(AutoField.Alliance.RED, AutoField.Start.ALLIANCE_WALL, AutoField.Slot.A, 0);
            sim.creepPast = v;
            while (sim.seq.phase() != FlowerAutoSequencer.Phase.FAULT && sim.t < 15) {
                sim.run(sim.t + DT / 2);
            }
            String id = "creep " + v;
            assertEquals(id, FlowerAutoSequencer.Phase.FAULT, sim.seq.phase());
            assertTrue(id + " " + sim.seq.fault(), sim.seq.fault().startsWith("early deploy aborted"));
            assertFalse(id, sim.robot.busy());
            AutoField.Pose at = sim.robot.pose();
            sim.run(30);
            assertTrue(id + " max " + sim.maxAlong, sim.maxAlong <= FlowerPlan.EARLY_MAX_ALONG_IN + 1e-6);
            assertTrue(id, sim.seq.collect().clearWait());
            assertEquals(id, 0, sim.stows);
            assertTrue(id, sim.robot.pose().distanceTo(at) < 1e-9);
            assertTrue(id + " " + sim.problems, sim.problems.isEmpty());
        }
    }

    @Test
    public void theEarlyHoldRule() {
        AutoField.Pose st = FlowerPlan.approach(AutoField.Alliance.RED);
        assertNull(FlowerPlan.earlyHoldRefusal(st, FlowerPlan.offset(st, -2, 0), 10));
        assertNull(FlowerPlan.earlyHoldRefusal(st, FlowerPlan.offset(st, 0.9, 0), -5));
        assertTrue(FlowerPlan.earlyHoldRefusal(st, FlowerPlan.offset(st, 1.2, 0), Double.NaN).contains("past"));
        assertTrue(FlowerPlan.earlyHoldRefusal(st, FlowerPlan.offset(st, 0.5, 0), 10).startsWith("would stop"));
        assertEquals("heading", FlowerPlan.earlyHoldRefusal(st, FlowerPlan.offset(st, -1, 3), 0));
    }

    /** 11 Dec coach: the collector + indexer keep running into the first PARK leg (COLLECT_TAIL_S after the STOW),
     *  then stop; a fault in the tail stops them at once */
    @Test
    public void theCollectorTailRunsIntoTheParkLeg() {
        Sim sim = new Sim(AutoField.Alliance.RED, AutoField.Start.ALLIANCE_WALL, AutoField.Slot.A, 0);
        sim.run(30);
        assertEquals(FlowerAutoSequencer.Phase.DONE, sim.seq.phase());
        assertTrue("park feed " + sim.parkFeedS, sim.parkFeedS > 0.3);
        assertTrue(sim.lastFeedT < sim.doneAt);
        assertTrue(sim.problems.toString(), sim.problems.isEmpty());

        Sim f = new Sim(AutoField.Alliance.RED, AutoField.Start.ALLIANCE_WALL, AutoField.Slot.A, 0);
        while (!(f.seq.phase() == FlowerAutoSequencer.Phase.PARK && f.seq.collect().tailActive(f.t)) && f.t < 20) {
            f.run(f.t + DT / 2);
        }
        assertEquals(FlowerAutoSequencer.Phase.PARK, f.seq.phase());
        f.loseAt = f.t;                                      // a localization loss on the PARK leg: FAULT
        f.run(30);
        assertEquals(FlowerAutoSequencer.Phase.FAULT, f.seq.phase());
        assertTrue(f.problems.toString(), f.problems.isEmpty());   // incl. "collector on in FAULT"
    }

    @Test
    public void theTimeModelOfTheEarlyDeploy() {
        assertEquals(0.57, FlowerPlan.earlySavingS(AutoField.Start.ALLIANCE_WALL), 0.05);
        assertTrue(FlowerPlan.earlySavingS(AutoField.Start.CELL_WALL) < FlowerPlan.earlySavingS(
                AutoField.Start.ALLIANCE_WALL));
    }

    // ---------------- helpers ----------------

    /** POLLEN touching each robot side at the start, every 1 in along the side */
    static List<double[]> preloads(AutoField.Pose st) {
        List<double[]> out = new ArrayList<>();
        double h = Math.toRadians(st.headingDeg), c = Math.cos(h), sn = Math.sin(h);
        double r = FlowerPlan.POLLEN_R_IN;
        for (int side = -1; side <= 1; side += 2) {
            for (double u = -FlowerPlan.REAR_IN; u <= FlowerPlan.FRONT_IN; u += 1.0) {
                double v = side * (FlowerPlan.HALF_W_IN + r);
                double bx = st.x + u * c - v * sn, by = st.y + u * sn + v * c;
                if (Math.abs(bx) <= FieldMap.FIELD_HALF_IN - r && Math.abs(by) <= FieldMap.FIELD_HALF_IN - r) {
                    out.add(new double[]{bx, by});
                }
            }
        }
        return out;
    }

    /** null = the swept body keeps {@code gap} from every ball */
    static String sweepHits(AutoField.Pose from, AutoField.Pose to, List<double[]> balls, double gap) {
        double h0 = from.headingDeg, h1 = FlowerPlan.endHeadingDeg(h0, to.headingDeg);
        int n = (int) Math.ceil(Math.max(from.distanceTo(to) / 0.25, Math.abs(h1 - h0))) + 1;
        for (int k = 0; k <= n; k++) {
            double t = (double) k / n, x = from.x + (to.x - from.x) * t, y = from.y + (to.y - from.y) * t;
            double h = Math.toRadians(h0 + (h1 - h0) * t);
            for (double[] b : balls) {
                if (FlowerPlan.distanceToBody(x, y, Math.cos(h), Math.sin(h), b[0], b[1])
                        < FlowerPlan.POLLEN_R_IN + gap) {
                    return String.format("ball at (%.1f, %.1f) from (%.1f, %.1f)", b[0], b[1], x, y);
                }
            }
        }
        return null;
    }

    /** smallest gap from our swept body to a partner robot (same footprint) at {@code partner} */
    static double minGapToBox(AutoField.Pose from, AutoField.Pose to, AutoField.Pose partner) {
        double best = Double.MAX_VALUE;
        double h0 = from.headingDeg, h1 = FlowerPlan.endHeadingDeg(h0, to.headingDeg);
        int n = (int) Math.ceil(Math.max(from.distanceTo(to) / 0.25, Math.abs(h1 - h0))) + 1;
        double ph = Math.toRadians(partner.headingDeg), pc = Math.cos(ph), ps = Math.sin(ph);
        for (int k = 0; k <= n; k++) {
            double t = (double) k / n, x = from.x + (to.x - from.x) * t, y = from.y + (to.y - from.y) * t;
            double h = Math.toRadians(h0 + (h1 - h0) * t), c = Math.cos(h), s = Math.sin(h);
            // sample the partner's outline against our body and our outline against the partner's body
            for (double[] q : outline(partner.x, partner.y, pc, ps)) {
                best = Math.min(best, FlowerPlan.distanceToBody(x, y, c, s, q[0], q[1]));
            }
            for (double[] q : outline(x, y, c, s)) {
                best = Math.min(best, FlowerPlan.distanceToBody(partner.x, partner.y, pc, ps, q[0], q[1]));
            }
        }
        return best;
    }

    static List<double[]> outline(double cx, double cy, double c, double s) {
        List<double[]> out = new ArrayList<>();
        double f = FlowerPlan.FRONT_IN, r = FlowerPlan.REAR_IN, w = FlowerPlan.HALF_W_IN;
        for (double u = -r; u <= f + 1e-9; u += 0.5) {
            for (double v : new double[]{-w, w}) {
                out.add(new double[]{cx + u * c - v * s, cy + u * s + v * c});
            }
        }
        for (double v = -w; v <= w + 1e-9; v += 0.5) {
            for (double u : new double[]{-r, f}) {
                out.add(new double[]{cx + u * c - v * s, cy + u * s + v * c});
            }
        }
        return out;
    }
}
