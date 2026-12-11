package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.logic.ManualFeed;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * MANUAL on SimRobot (coasting kicker / indexer, 1-loop-old encoder, 6.6 % flywheel dip per ball) with the MANUAL
 * geometry: ball 1 rests ON the kicker past the closed blocker pin. 11 Dec: the kicker runs ONLY while shooting with
 * the gate open, so ball 1 waits for the shot; RB HOLD = shoot (gate open at once, feed 0.9 + kicker at speed),
 * release = gate LOCKED at once (as the ShootRig web test the team accepted on 10 Dec).
 * Every step: no NaN, no blocker close in a loop that still commands the feed, no indexer JAM, kicker never far below
 * speed. BY DESIGN the release LOCKs on a stack that may still coast (the sim's "closed N s after the kicker stopped /
 * the last feed movement" rules) - those are counted and printed, not failed: watch for a pinched ball on the robot.
 */
public class ManualSimTest {
    private final TeleOpConfig cfg = new TeleOpConfig();
    private final SimRobot sim = new SimRobot(cfg);
    private final ManualLogic m = new ManualLogic(cfg);
    private final TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
    private TeleOpLogic.Outputs out;
    /** every step: the kicker ran below MANUAL's at-speed threshold / the indexer fed with the flywheel out of band */
    private int kickBelowSpeed = 0, feedBelowSpeed = 0, everRetracted = 0, kickWhileLocked = 0;

    public ManualSimTest() {
        sim.coast = true;
        sim.realism = true;
        sim.ball1OnKicker = true;
        sim.kickFloorFrac = ManualLogic.FEED_HOLD_FRACTION;
        step();
    }

    private void step() {
        sim.inputs(in);
        double rpmIn = in.shooterRpm;
        out = m.update(in, Double.NaN);
        m.feedWritten(in.t);
        m.blockerWritten(in.t);
        double target = m.targetRpm();
        // 10 Dec: a feed that started at speed runs non-stop through the dips (down to 85 %, by design)
        boolean nonStop = m.volleyFeeding();
        if (!nonStop && out.kicker != 0 && !(target > 0 && rpmIn >= ManualLogic.FLYWHEEL_OK_FRACTION * target)) {
            kickBelowSpeed++;
        }
        if (!nonStop && out.indexer > 0 && m.feed.state() == ManualFeed.State.FEED
                && !(rpmIn >= ManualLogic.FLYWHEEL_OK_FRACTION * target)) {
            feedBelowSpeed++;
        }
        if (out.blockerRetract) {
            everRetracted++;
        }
        if (out.kicker != 0 && !out.blockerRetract) {
            kickWhileLocked++;
        }
        sim.step(out, out.shooterRpm);
    }

    private void run(double s) {
        for (int i = 0; i < Math.round(s / sim.dt); i++) {
            step();
        }
    }

    private boolean runUntil(double maxS, java.util.function.BooleanSupplier done) {
        for (int i = 0; i < Math.round(maxS / sim.dt); i++) {
            step();
            if (done.getAsBoolean()) {
                return true;
            }
        }
        return false;
    }

    private void tapX() {
        in.x = true;
        step();
        in.x = false;
        step();
    }

    private void preload(int n) {
        sim.balls.clear();
        for (int i = 0; i < n; i++) {
            sim.balls.add(sim.topMm() - i * cfg.ballPitchMm);
        }
    }

    /** the sim's violations except the by-design "LOCK on a coasting feed" ones (counted, printed) */
    private List<String> hardViolations() {
        List<String> hard = new ArrayList<>();
        int coastLocks = 0;
        for (String v : sim.violations) {
            if (v.contains("s after the kicker stopped") || v.contains("s after the last feed movement")) {
                coastLocks++;
            } else {
                hard.add(v);
            }
        }
        if (coastLocks > 0) {
            System.out.println("MANUAL hold-to-shoot: " + coastLocks + " LOCK(s) on a coasting feed (by design)");
        }
        return hard;
    }

    private void clean() {
        List<String> hard = hardViolations();
        assertTrue(hard.toString(), hard.isEmpty());
        assertEquals("kicker below speed", 0, kickBelowSpeed);
        assertEquals("indexer fed with the flywheel out of its band", 0, feedBelowSpeed);
        assertEquals("kicker while the gate is locked", 0, kickWhileLocked);
    }

    @Test
    public void theKickerStaysOffWhileLockedSoTheHeldBall1WaitsForTheShot() {
        preload(2);
        run(1.0);
        assertEquals("flywheel off: kicker off", 0, out.kicker, 0);
        tapX();
        assertTrue(runUntil(4, m::atSpeed));
        run(2.0);
        assertEquals("11 Dec: no launch from a locked gate", 0, sim.fired);
        assertEquals(0, out.kicker, 0);
        assertEquals("no button: the blocker never opened", 0, everRetracted);
        assertEquals(2, sim.held());
        clean();
    }

    @Test
    public void rbHeldShootsOneToFourBallsAndTheReleaseLocksAtOnce() {
        for (int n = 1; n <= 4; n++) {
            ManualSimTest s = new ManualSimTest();
            s.preload(n);
            s.tapX();
            assertTrue(s.runUntil(4, s.m::atSpeed));
            s.run(0.3);
            s.in.rb = true;                                  // HOLD RB
            final int balls = n;
            assertTrue(n + ": all out", s.runUntil(6, () -> s.sim.fired == balls));
            assertTrue(s.out.blockerRetract);
            s.run(0.3);
            s.in.rb = false;                                 // release: LOCK in the same loop
            s.step();
            assertFalse(s.out.blockerRetract);
            assertEquals(0, s.out.kicker, 0);
            assertEquals(0, s.out.indexer, 0);
            assertEquals(ManualFeed.State.IDLE, s.m.feed.state());
            assertEquals(n + " balls", n, s.sim.fired);
            assertEquals(0, s.sim.held());
            assertTrue(s.m.lastButton(), s.m.lastButton().startsWith("RB -> gate LOCKED: RB released"));
            assertTrue("dips " + s.m.shots(), s.m.shots() >= 1 && s.m.shots() <= n);
            s.clean();
        }
    }

    @Test
    public void rbHeldBeforeTheFlywheelIsUpOpensAtOnceThenFeedsNonStop() {
        preload(4);
        tapX();
        in.rb = true;                                        // held at once: the gate opens, the feed waits for speed
        step();
        assertTrue(m.volley());
        assertTrue(out.blockerRetract);
        assertEquals(0, out.indexer, 0);
        double t0 = sim.t;
        double[] feedStart = {Double.NaN}, lastBall = {Double.NaN};
        int[] fired = {0}, off = {0};
        assertTrue(runUntil(10, () -> {
            if (Double.isNaN(feedStart[0]) && out.indexer > 0) {
                feedStart[0] = sim.t;
                assertTrue("the feed STARTS only at speed", m.atSpeed());
            }
            if (!Double.isNaN(feedStart[0]) && sim.fired < 4) {
                // every loop until ball 4: indexer at the feed power, kicker on - no pause per ball
                if (out.indexer != m.feed.feedPower || out.kicker != m.feed.kickerPower) {
                    off[0]++;
                }
            }
            if (sim.fired != fired[0]) {
                fired[0] = sim.fired;
                lastBall[0] = sim.t;
            }
            return sim.fired == 4;
        }));
        in.rb = false;
        step();
        assertFalse(out.blockerRetract);
        System.out.printf(java.util.Locale.US, "MANUAL HOLD 4 balls: press -> feed start %.2f s, feed start -> "
                + "ball 4 out %.2f s, press -> ball 4 %.2f s, %d loops paused (flywheel < 85 %%)%n", feedStart[0] - t0,
                lastBall[0] - feedStart[0], lastBall[0] - t0, off[0]);
        assertEquals(4, sim.fired);
        clean();
    }

    @Test
    public void atSpeedTheHoldFeedsAtOnceAndFiresFourBallsInAboutOneSecond() {
        preload(4);
        tapX();
        assertTrue(runUntil(4, m::atSpeed));
        run(0.3);
        double press = sim.t;
        in.rb = true;
        double[] feedStart = {Double.NaN};
        assertTrue(runUntil(6, () -> {
            if (Double.isNaN(feedStart[0]) && out.indexer > 0 && m.feed.state() == ManualFeed.State.FEED) {
                feedStart[0] = sim.t;
            }
            return sim.fired == 4;
        }));
        double pressToFeed = feedStart[0] - press, feedToLast = sim.t - feedStart[0];
        System.out.printf(java.util.Locale.US, "MANUAL HOLD at speed: press -> feed %.2f s (no back-off, no dwell),"
                + " balls 1-4 out %.2f s after the feed started%n", pressToFeed, feedToLast);
        assertTrue("feed at once: " + pressToFeed, pressToFeed <= sim.dt + 1e-9);
        assertTrue("4 balls within 1.5 s of feeding: " + feedToLast, feedToLast <= 1.5);
        in.rb = false;
        step();
        clean();
    }

    @Test
    public void theReleaseOrBLocksTheGateAtOnceMidVolley() {
        for (boolean useRb : new boolean[]{true, false}) {
            ManualSimTest s = new ManualSimTest();
            s.preload(4);
            s.tapX();
            assertTrue(s.runUntil(4, s.m::atSpeed));
            s.run(0.3);
            s.in.rb = true;
            assertTrue(s.runUntil(6, () -> s.sim.fired == 2));
            if (useRb) {
                s.in.rb = false;
            } else {
                s.in.b = true;
            }
            s.step();
            s.in.b = false;
            int fired = s.sim.fired;
            assertFalse(s.m.volley());
            assertTrue(s.m.volleyEnd(), s.m.volleyEnd().contains(useRb ? "RB released" : "B"));
            assertFalse("LOCKED in the same loop", s.out.blockerRetract);
            assertEquals(0, s.out.kicker, 0);
            assertEquals(0, s.out.indexer, 0);
            s.in.rb = false;
            s.run(2.0);
            assertFalse("stays closed", s.out.blockerRetract);
            assertTrue("at most the ball already on the coasting kicker", s.sim.fired <= fired + 1);
            assertEquals("kicker stays off while locked", 0, s.out.kicker, 0);
            if (!useRb) {
                assertEquals(0, s.out.shooterRpm, 0);
            }
            s.clean();
        }
    }
}