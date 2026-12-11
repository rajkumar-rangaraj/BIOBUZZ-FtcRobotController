package org.firstinspires.ftc.teamcode.lr1.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.fieldtour.FieldMap;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.MotorGuard;
import org.firstinspires.ftc.teamcode.lr1.teleop.ScoopControl;
import org.firstinspires.ftc.teamcode.lr1.teleop.TeleOpConfig;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/** FLOWER collect sequence: order, safety every loop, time cap, cancel, stall-guard abort, wiggle bounds */
public class FlowerCollectTest {
    private static final double DT = 0.02;

    /** one run: the robot at {@code start}, the FLOWER's stop face {@code blockAt} in ahead (NaN = none) */
    static final class Run {
        final FlowerCollect fc = new FlowerCollect(new TeleOpConfig());
        final FlowerCollect.Inputs in = new FlowerCollect.Inputs();
        final FlowerSim sim;
        final FlowerCollect.Motion motion = new FlowerCollect.Motion();
        final List<FlowerCollect.State> states = new ArrayList<>();
        final List<String> problems = new ArrayList<>();
        int deploys, stows, pwmOffs;
        double t = 0, deployT = Double.NaN, pwmOffT = Double.NaN, collectOnS = 0;
        double speedScale = 1.0;
        boolean allowForced = false, prevDriveZero = true;
        double coastUntil = -1, coast = 0;
        final AutoField.Pose start;

        Run(AutoField.Pose start, double blockAt) {
            this.start = start;
            sim = new FlowerSim(start);
            if (!Double.isNaN(blockAt)) {
                sim.blockFrom = start;
                sim.blockDirDeg = start.headingDeg;
                sim.blockMax = blockAt;
            }
        }

        FlowerCollect.Out step() {
            motion.update(t, sim.pose());
            in.pose = sim.pose();
            in.still = motion.still();
            FlowerCollect.State before = fc.state();
            FlowerCollect.Out o = fc.update(t, in);
            check(before, o);
            if (o.scoop == ScoopControl.Cmd.STOW && !allowForced) {
                // review 2: lift only with the wheels commanded 0 on the loop before, measured still, and clear
                if (!(prevDriveZero && in.still)) {
                    problems.add(t + ": STOW while moving / not commanded still");
                }
            }
            prevDriveZero = o.drive == null || maxAbs(o.drive) == 0;
            if (o.drive != null) {
                double[] p = o.drive.clone();
                for (int i = 0; i < 4; i++) {
                    p[i] *= speedScale;
                }
                sim.drive(p, DT);
            }
            if (coastUntil > t) {
                sim.drive(new double[]{-coast, -coast, -coast, -coast}, DT);   // e.g. still reversing after a jam
            }
            if (states.isEmpty() || states.get(states.size() - 1) != fc.state()) {
                states.add(fc.state());
            }
            t += DT;
            return o;
        }

        void check(FlowerCollect.State before, FlowerCollect.Out o) {
            if (o.kicker != 0 || o.shooterRpm != 0 || !o.gateLocked) {
                problems.add(t + ": shooting output");
            }
            if (o.indexer < 0 || o.indexer > FlowerCollect.STORE_POWER + 1e-9) {
                problems.add(t + ": indexer " + o.indexer + " is not the store power");
            }
            if (o.rollers != 0 && o.rollers != FlowerCollect.COLLECTOR_POWER) {
                problems.add(t + ": rollers " + o.rollers);
            }
            FlowerCollect.State s = fc.state();
            boolean swing = s == FlowerCollect.State.DEPLOY || s == FlowerCollect.State.STOW
                    || s == FlowerCollect.State.SETTLE;
            // 11 Dec coach: the feed keeps running through the LIFT (STOW) after a normal end; never while going DOWN
            boolean down = s == FlowerCollect.State.DEPLOY || s == FlowerCollect.State.SETTLE;
            if (down && (o.rollers != 0 || o.indexer != 0)) {
                problems.add(t + ": feed during a scoop swing (" + s + ")");
            }
            if (swing && (o.drive == null || maxAbs(o.drive) != 0)) {
                problems.add(t + ": drive during a scoop swing (" + s + ")");
            }
            if (o.drive != null && maxAbs(o.drive) > FlowerCollect.MAX_WHEEL_POWER + 1e-9) {
                problems.add(t + ": drive faster than the creep");
            }
            if (o.scoop == ScoopControl.Cmd.DEPLOY) {
                deploys++;
                deployT = t;
            } else if (o.scoop == ScoopControl.Cmd.STOW) {
                stows++;
                // review 1: never swing the scoop up near the FLOWER (unless the driver forced it)
                if (!allowForced && FlowerCollect.along(start, sim.pose())
                        > FlowerPlan.APPROACH_TO_CONTACT_IN - FlowerCollect.STOW_CLEAR_IN + 1e-6) {
                    problems.add(t + ": STOW near the FLOWER at " + sim.pose());
                }
            } else if (o.scoop == ScoopControl.Cmd.PWM_OFF) {
                pwmOffs++;
                pwmOffT = t;
            }
            if (o.rollers > 0) {
                collectOnS += DT;
            }
        }

        void runUntilDone(double maxS) {
            while (t < maxS && fc.state() != FlowerCollect.State.DONE) {
                step();
            }
        }
    }

    static double maxAbs(double[] p) {
        double m = 0;
        for (double v : p) {
            m = Math.max(m, Math.abs(v));
        }
        return m;
    }

    private static AutoField.Pose station() {
        return FlowerPlan.approach(AutoField.Alliance.RED);
    }

    @Test
    public void autoCollectRunsTheStatesInOrderAndEndsStowed() {
        Run r = new Run(station(), FlowerPlan.APPROACH_TO_CONTACT_IN - 0.3);   // stop face 0.3 in early
        assertNull(r.fc.startAuto(0));
        r.runUntilDone(20);
        List<FlowerCollect.State> want = new ArrayList<>();
        want.add(FlowerCollect.State.SETTLE);
        want.add(FlowerCollect.State.DEPLOY);
        want.add(FlowerCollect.State.IN);
        for (int c = 0; c < FlowerCollect.WIGGLE_CYCLES; c++) {
            want.add(FlowerCollect.State.WIGGLE_BACK);
            want.add(FlowerCollect.State.WIGGLE_IN);
        }
        want.add(FlowerCollect.State.DWELL);
        want.add(FlowerCollect.State.BACK_OFF);
        want.add(FlowerCollect.State.STOW_SETTLE);
        want.add(FlowerCollect.State.STOW);
        want.add(FlowerCollect.State.DONE);
        assertEquals(want, r.states);
        assertTrue(r.problems.toString(), r.problems.isEmpty());
        assertEquals(1, r.deploys);
        assertEquals(1, r.stows);
        assertEquals(1, r.pwmOffs);
        assertEquals(LR1Config.SCOOP_PWM_OFF_S, r.pwmOffT - r.deployT, DT + 1e-9);
        assertTrue("collector ran " + r.collectOnS, r.collectOnS > 2.0);
        int strokes = 1 + FlowerCollect.WIGGLE_CYCLES;
        assertEquals("wiggle done, stop face " + strokes + "/" + strokes, r.fc.endReason());
        assertEquals(strokes, r.fc.contacts());
        assertNull(r.fc.fault());
        assertTrue("back at the deploy station: " + r.sim.pose(), r.sim.pose().distanceTo(station()) < 1.0);
        assertTrue("whole collect " + r.t, r.t <= FlowerCollect.maxSeconds());
    }

    @Test
    public void wiggleReachesContactAndBackWithTheYaws() {
        Run r = new Run(station(), Double.NaN);
        r.fc.startAuto(0);
        double maxIn = 0, minYaw = 0, maxYaw = 0;
        while (r.t < 20 && r.fc.state() != FlowerCollect.State.DONE) {
            r.step();
            AutoField.Pose p = r.sim.pose();
            double along = (p.x - station().x) * Math.cos(Math.toRadians(station().headingDeg))
                    + (p.y - station().y) * Math.sin(Math.toRadians(station().headingDeg));
            maxIn = Math.max(maxIn, along);
            double yaw = AutoField.normalizeDeg(p.headingDeg - station().headingDeg);
            minYaw = Math.min(minYaw, yaw);
            maxYaw = Math.max(maxYaw, yaw);
        }
        // no FLOWER here: every contact move goes PAST the planned contact (never short of it) and is reported
        assertTrue("reached " + maxIn, maxIn >= FlowerPlan.APPROACH_TO_CONTACT_IN + FlowerCollect.CONTACT_OVERREACH_IN
                - FlowerCollect.CONTACT_TOL_IN - 0.01);
        assertTrue(maxIn <= FlowerPlan.APPROACH_TO_CONTACT_IN + FlowerCollect.CONTACT_OVERREACH_IN + 0.05);
        assertEquals(0, r.fc.contacts());
        assertEquals(1 + FlowerCollect.WIGGLE_CYCLES, r.fc.noContacts());
        assertEquals("wiggle done, stop face 0/" + (1 + FlowerCollect.WIGGLE_CYCLES), r.fc.endReason());
        if (FlowerCollect.WIGGLE_CYCLES >= 3) {                 // yaw 0 / + / - per cycle (11 Dec: 1 cycle = yaw 0 only)
            assertTrue("yaw " + minYaw + ".." + maxYaw, maxYaw > FlowerCollect.WIGGLE_YAW_DEG - 2
                    && minYaw < -FlowerCollect.WIGGLE_YAW_DEG + 2);
        }
        assertTrue(maxYaw < FlowerCollect.WIGGLE_YAW_DEG + 2 && minYaw > -FlowerCollect.WIGGLE_YAW_DEG - 2);
    }

    /** review 1 (GPT): the creep ends ON the stop face, wherever it is, not up to a waypoint tolerance short of it */
    @Test
    public void everyContactMoveEndsOnTheStopFace() {
        for (double face : new double[]{-0.8, -0.3, 0.0, 0.3}) {
            double at = FlowerPlan.APPROACH_TO_CONTACT_IN + face;
            Run r = new Run(station(), at);
            r.fc.startAuto(0);
            List<Double> ends = new ArrayList<>();
            FlowerCollect.State last = r.fc.state();
            while (r.t < 20 && r.fc.state() != FlowerCollect.State.DONE) {
                r.step();
                if ((last == FlowerCollect.State.IN || last == FlowerCollect.State.WIGGLE_IN) && r.fc.state() != last) {
                    ends.add(FlowerCollect.along(station(), r.sim.pose()));
                }
                last = r.fc.state();
            }
            assertEquals(1 + FlowerCollect.WIGGLE_CYCLES, ends.size());
            for (double e : ends) {
                assertEquals("stop face at " + face, at, e, 0.05);
            }
            assertEquals("stop face at " + face, 1 + FlowerCollect.WIGGLE_CYCLES, r.fc.contacts());
        }
    }

    @Test
    public void timeCapEndsASlowCollectAndBacksOff() {
        Run r = new Run(station(), Double.NaN);
        r.speedScale = 0.12;                                  // a very slow robot: every move runs to its timeout
        r.fc.startAuto(0);
        double collectStart = Double.NaN, backOffAt = Double.NaN;
        while (r.t < 30 && r.fc.state() != FlowerCollect.State.DONE) {
            r.step();
            if (Double.isNaN(collectStart) && r.fc.state() == FlowerCollect.State.IN) {
                collectStart = r.t - DT;
            }
            if (Double.isNaN(backOffAt) && r.fc.state() == FlowerCollect.State.BACK_OFF) {
                backOffAt = r.t - DT;
            }
        }
        // 11 Dec: with 1 wiggle cycle every stroke timing out (3 x 1.5 s + dwell) ends before the 6 s cap
        if (r.fc.endReason().startsWith("time cap")) {
            assertEquals(FlowerCollect.COLLECT_MAX_S, backOffAt - collectStart, 2 * DT + 1e-9);
        } else {
            assertTrue(r.fc.endReason(), backOffAt - collectStart <= FlowerCollect.COLLECT_MAX_S + 2 * DT);
        }
        assertEquals(FlowerCollect.State.DONE, r.fc.state());
        assertTrue(r.problems.toString(), r.problems.isEmpty());
        assertTrue("whole collect " + r.t, r.t <= FlowerCollect.maxSeconds() + DT);
    }

    @Test
    public void deadlineAndFourBallsEndTheCollectEarly() {
        Run r = new Run(station(), Double.NaN);
        r.in.deadline = 1.0;                                 // 11 Dec strokes are faster: a deadline during IN
        r.fc.startAuto(0);
        while (r.fc.state() != FlowerCollect.State.BACK_OFF && r.t < 10) {
            r.step();
        }
        assertEquals("AUTO deadline", r.fc.endReason());
        assertEquals(1.0, r.t, 2 * DT + 1e-9);

        Run b = new Run(station(), Double.NaN);
        b.fc.startAuto(0);
        while (b.fc.state() != FlowerCollect.State.WIGGLE_BACK && b.t < 10) {
            b.step();
        }
        b.in.balls = 4;
        b.step();
        assertEquals(FlowerCollect.State.BACK_OFF, b.fc.state());
        assertEquals("4 balls", b.fc.endReason());
    }

    /** review 1 (Opus): a stop at the FLOWER leaves the scoop DOWN and limp; it lifts only once backed off and still */
    @Test
    public void cancelAtTheFlowerLeavesTheScoopDownLimpUntilClear() {
        Run r = new Run(station(), Double.NaN);
        r.fc.startAuto(0);
        while (r.fc.state() != FlowerCollect.State.WIGGLE_IN && r.t < 10) {
            r.step();
        }
        r.fc.cancel(r.t, "B");
        FlowerCollect.Out o = r.step();
        assertEquals(FlowerCollect.State.CLEAR_WAIT, r.fc.state());
        assertEquals(ScoopControl.Cmd.PWM_OFF, o.scoop);     // limp on its bottom stop
        assertNull(o.drive);                                 // the driver has the robot
        assertEquals(0, o.rollers, 0);
        assertEquals(0, o.indexer, 0);
        assertTrue(r.fc.status(), r.fc.status().startsWith("SCOOP DOWN (limp)"));
        for (int i = 0; i < 100; i++) {                      // sitting at the FLOWER: never stows
            r.step();
        }
        assertEquals(0, r.stows);
        // the driver backs away 1 in at a time; it stows once clear and still
        while (FlowerCollect.along(station(), r.sim.pose()) > FlowerPlan.APPROACH_TO_CONTACT_IN - FlowerCollect.STOW_CLEAR_IN - 0.5) {
            assertEquals(FlowerCollect.State.CLEAR_WAIT, r.fc.state());
            r.sim.drive(new double[]{-0.1, -0.1, -0.1, -0.1}, DT);
            r.step();
        }
        r.runUntilDone(40);
        assertEquals(FlowerCollect.State.DONE, r.fc.state());
        assertEquals(1, r.stows);
        assertTrue(r.problems.toString(), r.problems.isEmpty());   // includes: no STOW near the FLOWER

        Run d = new Run(station(), Double.NaN);             // cancelled while swinging down at the station: stows
        d.fc.startAuto(0);
        while (d.fc.state() != FlowerCollect.State.DEPLOY) {
            d.step();
        }
        d.fc.cancel(d.t, "B");
        d.runUntilDone(5);
        assertEquals(1, d.stows);

        Run s = new Run(station(), Double.NaN);             // cancelled before the scoop moved: no scoop command
        s.fc.startAuto(0);
        s.fc.cancel(0, "B");
        s.runUntilDone(2);
        assertEquals(0, s.deploys + s.stows);
    }

    @Test
    public void forceStowIsTheDriversCallAndOnlyFromClearWait() {
        Run r = new Run(station(), Double.NaN);
        r.allowForced = true;
        r.fc.startAuto(0);
        while (r.fc.state() != FlowerCollect.State.DWELL && r.t < 10) {
            r.step();
        }
        r.fc.forceStow(r.t);                                 // not waiting: ignored
        assertEquals(FlowerCollect.State.DWELL, r.fc.state());
        r.fc.cancel(r.t, "B");
        r.step();
        r.fc.forceStow(r.t);
        FlowerCollect.Out o = r.step();                      // review 3: wheels 0 + still first (STOW_SETTLE)
        assertEquals(FlowerCollect.State.STOW_SETTLE, r.fc.state());
        assertEquals(ScoopControl.Cmd.NONE, o.scoop);
        assertEquals(ScoopControl.Cmd.STOW, r.step().scoop);
        r.runUntilDone(10);                                  // 11 Dec: the creep is 3 in longer (station moved back)
        assertEquals(FlowerCollect.State.DONE, r.fc.state());
    }

    @Test
    public void aJamStopsTheFeedAtOnceBacksOffAndStows() {
        for (boolean roller : new boolean[]{true, false}) {
            Run r = new Run(station(), Double.NaN);
            r.fc.startAuto(0);
            while (r.fc.state() != FlowerCollect.State.WIGGLE_BACK && r.t < 10) {
                r.step();
            }
            r.in.rollerJam = roller;
            r.in.indexerJam = !roller;
            FlowerCollect.Out o = r.step();
            assertEquals(0, o.rollers, 0);
            assertEquals(0, o.indexer, 0);
            assertEquals(FlowerCollect.State.BACK_OFF, r.fc.state());
            while (r.t < 20 && r.fc.state() != FlowerCollect.State.DONE) {
                o = r.step();
                assertEquals(0, o.rollers, 0);
                assertEquals(0, o.indexer, 0);
            }
            assertEquals(FlowerCollect.State.DONE, r.fc.state());
            assertTrue(r.fc.fault(), r.fc.fault().startsWith(roller ? "COLLECTOR JAM" : "INDEXER JAM"));
            assertEquals(1, r.stows);
            assertTrue(r.sim.pose().distanceTo(station()) < 1.0);
        }
    }

    /** review 2 (GPT): a robot still coasting backwards when the back-off ends is never lifted until it is still */
    @Test
    public void afterAJamTheScoopLiftsOnlyOnceTheRobotIsStill() {
        Run r = new Run(station(), Double.NaN);
        r.fc.startAuto(0);
        while (r.fc.state() != FlowerCollect.State.WIGGLE_BACK && r.t < 10) {
            r.step();
        }
        r.in.rollerJam = true;
        r.coast = 0.05;                                      // ~4 in/s backwards, until 0.4 s after the back-off
        while (r.fc.state() == FlowerCollect.State.BACK_OFF || r.fc.state() == FlowerCollect.State.WIGGLE_BACK) {
            r.coastUntil = r.t + 0.4;
            r.step();
        }
        double stowAt = Double.NaN;
        while (r.t < 10 && r.fc.state() != FlowerCollect.State.DONE) {
            r.step();
            if (Double.isNaN(stowAt) && r.fc.state() == FlowerCollect.State.STOW) {
                stowAt = r.t;
            }
        }
        assertTrue("lifted at " + stowAt + " while coasting until " + r.coastUntil, stowAt > r.coastUntil);
        assertEquals(1, r.stows);
        assertTrue(r.problems.toString(), r.problems.isEmpty());
    }

    /**
     * 11 Dec robot log flower_131435: WIGGLE_BACK took 1.03 s and WIGGLE_IN 0.90 s (P 0.05 / in crawled at 1-3 in/s
     * near the targets, the back stroke waited for the heading drift to get back inside 1.5 deg, the contact for 0.3 s).
     * Stop face 0.25 in short (as on the robot), a 2.5 deg drift, the robot moving only 50 % of the command (drag
     * backing out of the FLOWER): each stroke ends promptly, the back stroke is 2 in from where the face stopped it
     */
    @Test
    public void theStrokesEndPromptly() {
        for (double face : new double[]{-0.25, -0.9}) {
            Run r = new Run(station(), FlowerPlan.APPROACH_TO_CONTACT_IN + face);
            r.speedScale = 0.5;
            r.fc.startAuto(0);
            FlowerCollect.State last = r.fc.state();
            double since = 0, contactAt = Double.NaN;
            java.util.Map<FlowerCollect.State, Double> took = new java.util.EnumMap<>(FlowerCollect.State.class);
            while (r.t < 15 && r.fc.state() != FlowerCollect.State.DONE) {
                r.step();
                FlowerCollect.State s = r.fc.state();
                if (s != last) {
                    took.put(last, r.t - since);
                    since = r.t;
                    if (last == FlowerCollect.State.IN) {
                        contactAt = FlowerCollect.along(station(), r.sim.pose());
                        r.sim.hDeg += 2.5;                   // the heading drift seen in the log
                    }
                    if (last == FlowerCollect.State.WIGGLE_BACK) {
                        double stroke = contactAt - FlowerCollect.along(station(), r.sim.pose());
                        assertEquals("face " + face + " back stroke", FlowerCollect.WIGGLE_BACK_IN, stroke, 0.35);
                    }
                    last = s;
                }
            }
            assertTrue("face " + face + " back " + took, took.get(FlowerCollect.State.WIGGLE_BACK) <= 0.6);
            assertTrue("face " + face + " in " + took, took.get(FlowerCollect.State.WIGGLE_IN) <= 0.7);
            assertEquals(2, r.fc.contacts());
            assertTrue(r.problems.toString(), r.problems.isEmpty());
        }
    }

    /** review 1 (GPT): Pedro arriving AFTER the PWM-off (1.12 s after the early deploy) goes straight to IN; an early
     *  arrival waits the rest of the swing */
    @Test
    public void anEarlyDeployArrivalAfterThePwmOffGoesToIn() {
        for (double arrive : new double[]{1.12, 0.3}) {
            FlowerCollect fc = new FlowerCollect(new TeleOpConfig());
            FlowerCollect.Inputs in = new FlowerCollect.Inputs();
            in.pose = station();
            assertNull(fc.startEarly(0));
            boolean pwmOff = false;
            double t = 0;
            for (; t < arrive - 1e-9; t += DT) {
                FlowerCollect.Out o = fc.update(t, in);
                pwmOff |= o.scoop == ScoopControl.Cmd.PWM_OFF;
                assertNull(o.drive);                         // Pedro's
            }
            assertEquals(arrive > LR1Config.SCOOP_PWM_OFF_S, pwmOff);
            fc.arrived(t, station());
            assertEquals("arrive " + arrive, arrive >= LR1Config.SCOOP_MOVE_S ? FlowerCollect.State.IN
                    : FlowerCollect.State.DEPLOY, fc.state());
            for (; t < Math.max(arrive, LR1Config.SCOOP_MOVE_S) + 0.06; t += DT) {
                fc.update(t, in);
            }
            assertEquals("arrive " + arrive, FlowerCollect.State.IN, fc.state());
        }
    }

    /** review 1 (GPT): a heading correction with no forward travel is no contact; a stroke stalling 3 in short is a
     *  failed stroke - both end the collect through the normal back-off, logged */
    @Test
    public void aStallShortOfTheContactIsAFailedStrokeNotAContact() {
        for (double face : new double[]{0.05, FlowerPlan.APPROACH_TO_CONTACT_IN - 3.0}) {
            Run r = new Run(station(), face);
            r.fc.startAuto(0);
            boolean rotated = false;
            while (r.t < 15 && r.fc.state() != FlowerCollect.State.DONE) {
                r.step();
                if (!rotated && r.fc.state() == FlowerCollect.State.IN) {
                    r.sim.hDeg += 3.0;                       // a heading correction to make
                    rotated = true;
                }
                assertTrue(r.fc.state() != FlowerCollect.State.WIGGLE_BACK);
            }
            assertEquals(FlowerCollect.State.DONE, r.fc.state());
            assertEquals("face " + face, 0, r.fc.contacts());
            assertTrue(r.fc.endReason(), r.fc.endReason().startsWith("stroke stalled"));
            assertEquals(1, r.stows);
            assertTrue(r.problems.toString(), r.problems.isEmpty());
        }
    }

    /** 11 Dec coach: after a normal end the collector + indexer (store) run through the settle, the lift and
     *  COLLECT_TAIL_S after the STOW command, then stop; a jam in the tail or a cancel stops them at once */
    @Test
    public void theCollectorRunsThroughTheLiftAndTheTail() {
        Run r = new Run(station(), FlowerPlan.APPROACH_TO_CONTACT_IN - 0.25);
        r.fc.startAuto(0);
        double stowAt = Double.NaN, lastOn = Double.NaN;
        boolean onInSettle = false, onInStow = false;
        while (r.t < 15) {
            FlowerCollect.Out o = r.step();
            if (o.scoop == ScoopControl.Cmd.STOW) {
                stowAt = r.t - DT;
            }
            onInSettle |= r.fc.state() == FlowerCollect.State.STOW_SETTLE && o.rollers == FlowerCollect.COLLECTOR_POWER;
            onInStow |= r.fc.state() == FlowerCollect.State.STOW && o.rollers == FlowerCollect.COLLECTOR_POWER;
            assertTrue(o.indexer <= FlowerCollect.STORE_POWER + 1e-9 && o.kicker == 0 && o.gateLocked);
            if (o.rollers > 0) {
                lastOn = r.t - DT;
            }
        }
        assertTrue(onInSettle && onInStow);
        assertEquals(FlowerCollect.COLLECT_TAIL_S, lastOn - stowAt, 2 * DT);
        assertFalse(r.fc.tailActive(r.t));
        assertTrue(r.problems.toString(), r.problems.isEmpty());

        for (int k = 0; k < 2; k++) {                        // a jam in the tail / a B (cancel) in the tail
            Run j = new Run(station(), FlowerPlan.APPROACH_TO_CONTACT_IN - 0.25);
            j.fc.startAuto(0);
            while (j.t < 15 && !j.fc.tailActive(j.t)) {
                j.step();
            }
            assertTrue(j.fc.tailActive(j.t));
            if (k == 0) {
                j.in.rollerJam = true;
            } else {
                j.fc.cancel(j.t, "B");
            }
            FlowerCollect.Out o = j.step();
            assertEquals(0, o.rollers, 0);
            assertEquals(0, o.indexer, 0);
            assertFalse(j.fc.tailActive(j.t));
        }
    }

    /** review 2 (GPT): the manual cap enters CLEAR_WAIT with the feed on - it stops FEED_CLEAR_WAIT_MAX_S later even
     *  if the scoop never lifts (60 s) */
    @Test
    public void theFeedInClearWaitIsBounded() {
        Run r = new Run(station(), Double.NaN);
        r.fc.startManual(0);
        while (r.fc.state() != FlowerCollect.State.CLEAR_WAIT && r.t < 30) {
            r.step();
        }
        double enter = r.t - DT, lastOn = Double.NaN;
        while (r.t < 60) {
            FlowerCollect.Out o = r.step();
            if (o.rollers > 0 || o.indexer > 0) {
                lastOn = r.t - DT;
            }
        }
        assertTrue(r.fc.clearWait());
        assertTrue("last on " + lastOn + " entered " + enter,
                lastOn - enter <= FlowerCollect.FEED_CLEAR_WAIT_MAX_S + DT);
    }

    @Test
    public void thePackedStackRuleRestsTheIndexerBeforeTheStallGuardCanLatchAJam() {
        Run r = new Run(station(), Double.NaN);
        r.fc.startAuto(0);
        MotorGuard guard = new MotorGuard();
        guard.stallPower = LR1Config.INDEXER_STALL_POWER;
        r.in.idxVel = 0;                                     // the stack sits on the locked gate: never moves
        boolean rested = false;
        while (r.t < 20 && r.fc.state() != FlowerCollect.State.DONE) {
            FlowerCollect.Out o = r.step();
            guard.update(r.t, o.indexer, Double.NaN, 0);
            rested |= r.fc.packed();
        }
        assertTrue(rested);
        assertTrue(guard.state() != MotorGuard.State.JAM && guard.totalTrips() == 0);
    }

    /** 11 Dec merge: a parked encoder reads -20 / 0 / +20 - still at 45 t/s, so the packed-stack rule still rests */
    @Test
    public void thePackedStackRuleRestsOnAPlusMinus20Encoder() {
        Run r = new Run(station(), Double.NaN);
        r.fc.startAuto(0);
        double[] noise = {-20, 0, 20};
        boolean rested = false;
        for (int i = 0; r.t < 20 && r.fc.state() != FlowerCollect.State.DONE; i++) {
            r.in.idxVel = noise[i % 3];
            r.step();
            rested |= r.fc.packed();
        }
        assertTrue("the old 20 t/s test never saw the stall", rested);
    }

    /** review 1 (Opus): pose lost at the FLOWER = limp, never a stow there; the pose back = a controlled back-off */
    @Test
    public void poseLostAtTheFlowerGoesLimpThenBacksOffWhenThePoseReturns() {
        Run r = new Run(station(), Double.NaN);
        r.fc.startAuto(0);
        while (r.fc.state() != FlowerCollect.State.WIGGLE_BACK && r.t < 10) {
            r.step();
        }
        r.step();                                            // just leaving the FLOWER
        boolean pwmOff = false;
        for (int i = 0; i < 50; i++) {
            r.in.pose = null;
            FlowerCollect.Out o = r.fc.update(r.t, r.in);
            assertEquals(0, maxAbs(o.drive), 0);
            assertTrue(o.scoop != ScoopControl.Cmd.STOW);
            pwmOff |= o.scoop == ScoopControl.Cmd.PWM_OFF;
            r.t += DT;
        }
        assertEquals(FlowerCollect.State.CLEAR_WAIT, r.fc.state());
        assertTrue(pwmOff);
        assertEquals("pose lost", r.fc.fault());
        r.runUntilDone(20);                                  // the pose is back
        assertEquals(FlowerCollect.State.DONE, r.fc.state());
        assertEquals(1, r.stows);
        assertTrue(r.problems.toString(), r.problems.isEmpty());
        assertTrue(r.sim.pose().distanceTo(station()) < 1.0);

        Run n = new Run(station(), Double.NaN);             // an AUTO fault meanwhile: never drives, stays limp
        n.fc.startAuto(0);
        while (n.fc.state() != FlowerCollect.State.WIGGLE_IN && n.t < 10) {
            n.step();
        }
        for (int i = 0; i < 20; i++) {
            n.in.pose = null;
            n.fc.update(n.t, n.in);
            n.t += DT;
        }
        n.fc.cancel(n.t, "AUTO fault");
        for (int i = 0; i < 200; i++) {
            n.in.pose = null;
            FlowerCollect.Out o = n.fc.update(n.t, n.in);
            assertTrue(o.scoop != ScoopControl.Cmd.STOW);
            n.t += DT;
        }
        assertTrue(n.fc.clearWait());
    }

    /** review 3: a pose that comes back from (0, 0, 0) after a dropout is rejected: hard fault, limp, never drives */
    @Test
    public void aJumpedPoseAfterADropoutLatchesAFaultAndNeverDrives() {
        Run r = new Run(station(), Double.NaN);
        r.fc.startAuto(0);
        while (r.fc.state() != FlowerCollect.State.WIGGLE_IN && r.t < 10) {
            r.step();
        }
        for (int i = 0; i < 25; i++) {                       // 0.5 s without a pose
            r.in.pose = null;
            r.fc.update(r.t, r.in);
            r.t += DT;
        }
        int stows = r.stows;
        for (int i = 0; i < 200; i++) {
            r.in.pose = new AutoField.Pose(0, 0, 0);         // the rebooted Pinpoint
            r.in.still = true;
            FlowerCollect.Out o = r.fc.update(r.t, r.in);
            assertTrue(o.drive == null || maxAbs(o.drive) == 0);
            assertTrue(o.scoop != ScoopControl.Cmd.STOW);
            assertTrue(r.fc.state() != FlowerCollect.State.BACK_OFF);
            r.t += DT;
        }
        assertTrue(r.fc.poseFault(), r.fc.poseFault().startsWith("POSE JUMP"));
        assertTrue(r.fc.clearWait());
        assertEquals(stows, r.stows);
    }

    /** review 4: with the wheels held by the sequence the envelope is fixed (4 in / 20 deg) whatever the gap - at every
     *  FLOWER: a return 5 in or 25 deg off after 1.9 s is rejected, 3 in / 15 deg is accepted */
    @Test
    public void theJumpEnvelopeDoesNotGrowWithTheGapWhileTheWheelsAreHeld() {
        for (FieldMap.Place f : FieldMap.Place.values()) {
            if (!f.name().startsWith("FLOWER")) {
                continue;
            }
            double[][] cases = {{5, 0, 0}, {0, 0, 25}, {3, 0, 0}, {0, 0, 15}, {2, 2, 10}};
            boolean[] rejected = {true, true, false, false, false};
            for (int k = 0; k < cases.length; k++) {
                Run r = new Run(FlowerPlan.station(f), Double.NaN);
                r.fc.startAuto(0);
                while (r.fc.state() != FlowerCollect.State.WIGGLE_IN && r.t < 10) {
                    r.step();
                }
                AutoField.Pose last = r.sim.pose();
                for (double e = 0; e < 1.9; e += DT) {
                    r.in.pose = null;
                    FlowerCollect.Out o = r.fc.update(r.t, r.in);
                    assertTrue(o.drive != null && maxAbs(o.drive) == 0);   // the wheels held at 0 meanwhile
                    r.t += DT;
                }
                r.in.pose = new AutoField.Pose(last.x + cases[k][0], last.y + cases[k][1], last.headingDeg + cases[k][2]);
                r.in.still = true;
                r.fc.update(r.t, r.in);
                assertEquals(f + " case " + k, rejected[k], r.fc.poseFault() != null);
            }
        }
    }

    /** review 5: an accepted return after a short dropout (< 0.25 s) during IN never resumes the inward stroke */
    @Test
    public void aShortDropoutDuringInGoesStraightToTheBackOff() {
        Run r = new Run(station(), Double.NaN);
        r.fc.startAuto(0);
        while ((r.fc.state() != FlowerCollect.State.IN || FlowerCollect.along(station(), r.sim.pose()) < 3.0)
                && r.t < 10) {
            r.step();                                        // well into the inward stroke
        }
        for (int i = 0; i < 8; i++) {                        // 0.16 s without a pose: not limp yet
            r.in.pose = null;
            r.fc.update(r.t, r.in);
            r.t += DT;
        }
        assertEquals(FlowerCollect.State.IN, r.fc.state());
        r.step();                                            // the pose is back (here: 0 in off)
        assertEquals(FlowerCollect.State.BACK_OFF, r.fc.state());
        assertTrue(r.fc.poseUncertain());
        assertEquals("pose uncertain after dropout", r.fc.endReason());
        while (r.t < 10 && r.fc.state() != FlowerCollect.State.DONE) {
            r.step();
            assertTrue(r.fc.state() != FlowerCollect.State.IN && r.fc.state() != FlowerCollect.State.WIGGLE_IN);
        }
        assertEquals(FlowerCollect.State.DONE, r.fc.state());
        assertEquals(1, r.stows);
        assertTrue(r.problems.toString(), r.problems.isEmpty());
    }

    /** review 3: a pose back after the recovery deadline = no back-off: limp, robot stays (the AUTO's budget) */
    @Test
    public void noRecoveryPastRecoverBy() {
        Run r = new Run(station(), Double.NaN);
        r.fc.startAuto(0);
        while (r.fc.state() != FlowerCollect.State.WIGGLE_IN && r.t < 10) {
            r.step();
        }
        r.in.recoverBy = r.t + 0.3;
        for (int i = 0; i < 25; i++) {
            r.in.pose = null;
            r.fc.update(r.t, r.in);
            r.t += DT;
        }
        AutoField.Pose at = r.sim.pose();
        for (int i = 0; i < 200; i++) {
            FlowerCollect.Out o = r.step();
            assertTrue(o.drive == null || maxAbs(o.drive) == 0);
        }
        assertTrue(r.fc.clearWait());
        assertTrue(r.fc.fault(), r.fc.fault().startsWith("no time to recover"));
        assertTrue(r.sim.pose().distanceTo(at) < 1e-9);
        assertEquals(0, r.stows);
    }

    /** review 3: the driver's lift (forceStow) also waits for wheels 0 and still */
    @Test
    public void forceStowWaitsForStill() {
        Run r = new Run(station(), Double.NaN);
        r.allowForced = true;
        r.fc.startManual(0);
        while (r.fc.state() != FlowerCollect.State.HOLD && r.t < 5) {
            r.step();
        }
        r.fc.cancel(r.t, "X");
        r.step();
        assertTrue(r.fc.clearWait());
        r.fc.forceStow(r.t);
        r.coast = 0.05;                                      // still rolling for 0.3 s
        r.coastUntil = r.t + 0.3;
        double stowAt = Double.NaN;
        while (r.t < 5 && r.fc.state() != FlowerCollect.State.DONE) {
            r.step();
            if (Double.isNaN(stowAt) && r.fc.state() == FlowerCollect.State.STOW) {
                stowAt = r.t;
            }
        }
        assertTrue("lifted at " + stowAt, stowAt > r.coastUntil);
        assertEquals(1, r.stows);
    }

    @Test
    public void aMovingRobotIsRefused() {
        FlowerCollect fc = new FlowerCollect(new TeleOpConfig());
        FlowerCollect.Inputs in = new FlowerCollect.Inputs();
        in.pose = station();
        in.still = false;
        fc.startAuto(0);
        double t = 0;
        while (t < 2 && fc.active()) {
            FlowerCollect.Out o = fc.update(t, in);
            assertEquals(ScoopControl.Cmd.NONE, o.scoop);
            t += DT;
        }
        assertFalse(fc.active());
        assertEquals("robot not still", fc.fault());
    }

    @Test
    public void manualCollectLetsTheDriverDriveAndStopsAtItsCapWithTheScoopLimp() {
        Run r = new Run(station(), Double.NaN);
        assertNull(r.fc.startManual(0));
        while (r.fc.state() != FlowerCollect.State.HOLD && r.t < 5) {
            r.step();
        }
        FlowerCollect.Out o = r.step();
        assertNull(o.drive);
        assertEquals(FlowerCollect.COLLECTOR_POWER, o.rollers, 0);
        assertFalse(r.fc.drives());
        while (r.fc.state() == FlowerCollect.State.HOLD && r.t < 40) {
            r.step();
        }
        assertTrue(r.fc.endReason(), r.fc.endReason().startsWith("time cap 20"));
        assertEquals(FlowerCollect.State.CLEAR_WAIT, r.fc.state());
        assertEquals(0, r.stows);
        while (FlowerCollect.along(station(), r.sim.pose()) > -FlowerCollect.STOW_CLEAR_IN - 0.5) {
            assertEquals(FlowerCollect.State.CLEAR_WAIT, r.fc.state());
            r.sim.drive(new double[]{-0.1, -0.1, -0.1, -0.1}, DT);    // the driver backs away
            r.step();
        }
        r.runUntilDone(70);
        assertEquals(1, r.stows);
        assertTrue(r.problems.toString(), r.problems.isEmpty());
    }

    @Test
    public void creepDriveIsCappedAndStopsAtTheGoal() {
        AutoField.Pose a = new AutoField.Pose(0, 0, 0);
        assertNull(FlowerCollect.CreepDrive.powers(a, new AutoField.Pose(0.2, 0.3, 1)));
        double[] p = FlowerCollect.CreepDrive.powers(a, new AutoField.Pose(10, 0, 0));
        assertNotNull(p);
        for (double v : p) {
            assertEquals(FlowerCollect.CREEP_POWER, v, 1e-9);   // straight ahead at the creep power
        }
    }

    /** every FLOWER: the wiggle targets and the moves between them keep the body off the walls, the HIVE, the FLOWERs */
    @Test
    public void wiggleStaysInsideTheFieldAndClearOfTheHiveAndTheFlowers() {
        for (FieldMap.Place f : FieldMap.Place.values()) {
            if (!f.name().startsWith("FLOWER")) {
                continue;
            }
            AutoField.Pose anchor = FlowerPlan.station(f);
            AutoField.Pose prev = anchor;
            for (double[] tg : FlowerCollect.targets()) {
                AutoField.Pose p = FlowerPlan.offset(anchor, tg[0], tg[1]);
                assertNull(f + " " + p, FlowerPlan.sweptProblem(prev, p, FlowerPlan.WALL_GAP_IN, f));
                // a 0.5 in overshoot past contact still never puts the body onto its own FLOWER
                AutoField.Pose over = FlowerPlan.offset(anchor, tg[0] + 0.5, tg[1]);
                double h = Math.toRadians(over.headingDeg);
                assertTrue(f + " overshoot", FlowerPlan.distanceToBody(over.x, over.y, Math.cos(h), Math.sin(h), f.x,
                        f.y) > FlowerPlan.FLOWER_R_IN);
                prev = p;
            }
            // review 4: the back-off may go JUMP_MAX_IN further back (pose uncertainty after a dropout)
            AutoField.Pose back = FlowerPlan.offset(anchor, -FlowerCollect.JUMP_MAX_IN, 0);
            assertNull(f + " extended back-off", FlowerPlan.sweptProblem(FlowerPlan.offset(anchor,
                    FlowerPlan.APPROACH_TO_CONTACT_IN, 0), back, FlowerPlan.WALL_GAP_IN, f));
        }
    }
}
