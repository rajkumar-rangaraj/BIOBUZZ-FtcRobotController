package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.logic.ManualFeed;
import org.junit.Test;

/**
 * MANUAL on SimRobot (coasting kicker / indexer, 1-loop-old encoder, 6.6 % flywheel dip per ball) with the MANUAL
 * geometry: ball 1 rests ON the kicker past the closed blocker pin. 11 Dec: the kicker runs ONLY while shooting with
 * the gate open, so ball 1 waits for the shot; RB HOLD = shoot (the gate unlocks at once, feed 0.9 + kicker
 * {@link ManualFeed#OPEN_DELAY_S} later and at speed). Review round 1: every exit stops the feed at once and LOCKs
 * once the stack is still (< 45 t/s) or {@link ManualFeed#HOLD_CLOSE_MAX_S} after the stop.
 * Every step (SimRobot.manualLockRule): no NaN, no LOCK in a loop that still commands the feed, no LOCK on a stack moving
 * >= 45 t/s within 0.15 s of the feed stop, no feed within 0.12 s of the UNLOCK, no indexer JAM, kicker never far below
 * speed, never a kicker while the gate is locked.
 */
public class ManualSimTest {
    /** 13 Dec: the hand-off at the front (FrontLoad) - MANUAL has no LOAD RANGE gate, the sim checks it */
    private final TeleOpConfig cfg = FrontLoad.cfg();
    private final SimRobot sim = new SimRobot(cfg);
    private final ManualLogic m = new ManualLogic(cfg);
    private final TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
    private TeleOpLogic.Outputs out;
    /** every step: the kicker ran below MANUAL's at-speed threshold / the indexer fed with the flywheel out of band */
    private int kickBelowSpeed = 0, feedBelowSpeed = 0, everRetracted = 0, kickWhileLocked = 0, locks = 0;
    private boolean lastRetract = false;
    private double feedStopT = Double.NaN, maxLockAfterStopS = 0;

    public ManualSimTest() {
        sim.coast = true;
        sim.realism = true;
        sim.ball1OnKicker = true;
        sim.manualLockRule = true;
        sim.manualLockMaxS = ManualFeed.HOLD_CLOSE_MAX_S;
        sim.manualOpenDelayS = ManualFeed.OPEN_DELAY_S;
        sim.manualKickerCoastS = ManualFeed.KICKER_COAST_S;
        sim.kickFloorFrac = ManualLogic.FEED_HOLD_FRACTION;
        step();
    }

    /** runs after the sim filled the inputs (faults the sim has no model for) */
    private java.util.function.Consumer<TeleOpLogic.Inputs> extra = i -> { };

    private void step() {
        sim.inputs(in);
        extra.accept(in);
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
        boolean feeding = out.kicker != 0 || out.indexer > 0;
        if (feeding) {
            feedStopT = Double.NaN;
        } else if (Double.isNaN(feedStopT)) {
            feedStopT = in.t;                                // the first loop with the feed commands at 0
        }
        if (lastRetract && !out.blockerRetract) {
            locks++;
            maxLockAfterStopS = Math.max(maxLockAfterStopS, in.t - feedStopT);
        }
        lastRetract = out.blockerRetract;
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

    private void clean() {
        assertTrue(sim.violations.toString(), sim.violations.isEmpty());
        assertEquals("kicker below speed", 0, kickBelowSpeed);
        assertEquals("indexer fed with the flywheel out of its band", 0, feedBelowSpeed);
        assertEquals("kicker while the gate is locked", 0, kickWhileLocked);
        assertTrue("a LOCK came " + maxLockAfterStopS + " s after the feed stop",
                maxLockAfterStopS <= ManualFeed.HOLD_CLOSE_MAX_S + sim.dt + 1e-9);
    }

    /** RB released: feed 0 at once, the gate stays open one loop at least, LOCKs within HOLD_CLOSE_MAX_S */
    private void releaseAndLock() {
        in.rb = false;
        step();
        assertEquals("feed stops at once", 0, out.kicker, 0);
        assertEquals(0, out.indexer, 0);
        assertTrue("no LOCK in the release loop", out.blockerRetract);
        double t0 = sim.t;
        assertTrue(runUntil(ManualFeed.HOLD_CLOSE_MAX_S + 0.05, () -> !out.blockerRetract));
        assertTrue(sim.t - t0 <= ManualFeed.HOLD_CLOSE_MAX_S + sim.dt + 1e-9);
        assertEquals(ManualFeed.State.IDLE, m.feed.state());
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
    public void rbHeldShootsOneToFourBallsAndTheReleaseLocksOnceStill() {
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
            s.releaseAndLock();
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
        releaseAndLock();
        System.out.printf(java.util.Locale.US, "MANUAL HOLD 4 balls: press -> feed start %.2f s, feed start -> "
                + "ball 4 out %.2f s, press -> ball 4 %.2f s, %d loops paused (flywheel < 85 %%)%n", feedStart[0] - t0,
                lastBall[0] - feedStart[0], lastBall[0] - t0, off[0]);
        assertEquals(4, sim.fired);
        clean();
    }

    @Test
    public void atSpeedTheHoldFeedsAfterTheOpenDelayAndFiresFourBallsInAboutOneSecond() {
        preload(4);
        tapX();
        assertTrue(runUntil(4, m::atSpeed));
        run(0.3);
        double press = sim.t;
        in.rb = true;
        double[] feedStart = {Double.NaN};
        assertTrue(runUntil(6, () -> {
            if (Double.isNaN(feedStart[0]) && (out.indexer > 0 || out.kicker != 0)) {
                feedStart[0] = sim.t;
            }
            return sim.fired == 4;
        }));
        double pressToFeed = feedStart[0] - press, feedToLast = sim.t - feedStart[0];
        System.out.printf(java.util.Locale.US, "MANUAL HOLD at speed: press -> feed %.2f s (open delay %.2f s),"
                + " balls 1-4 out %.2f s after the feed started, press -> ball 4 %.2f s%n", pressToFeed,
                ManualFeed.OPEN_DELAY_S, feedToLast, sim.t - press);
        assertTrue("feed after the open delay: " + pressToFeed, pressToFeed >= ManualFeed.OPEN_DELAY_S - 1e-9
                && pressToFeed <= ManualFeed.OPEN_DELAY_S + 2 * sim.dt + 1e-9);
        assertTrue("4 balls within 1.5 s of feeding: " + feedToLast, feedToLast <= 1.5);
        releaseAndLock();
        clean();
    }

    /** review round 1: release, B, a fault or the flywheel off mid-volley - feed 0 at once, LOCK only once still */
    @Test
    public void everyExitMidVolleyStopsTheFeedAtOnceAndLocksOnlyOnceStill() {
        for (String exit : new String[]{"release", "B", "fault", "dead shooter"}) {
            ManualSimTest s = new ManualSimTest();
            s.preload(4);
            s.tapX();
            assertTrue(s.runUntil(4, s.m::atSpeed));
            s.run(0.3);
            s.in.rb = true;
            assertTrue(exit, s.runUntil(6, () -> s.sim.fired == 2 && s.out.indexer > 0));
            if (exit.equals("release")) {
                s.in.rb = false;
            } else if (exit.equals("B")) {
                s.in.b = true;
            } else if (exit.equals("fault")) {
                s.extra = i -> i.indexerFault = "INDEXER JAM: test";
            } else {
                s.extra = i -> i.hasShooter = false;
            }
            s.step();
            s.in.b = false;
            int fired = s.sim.fired;
            assertFalse(exit, s.m.volley());
            assertEquals(exit + ": kicker 0 at once", 0, s.out.kicker, 0);
            assertEquals(exit + ": indexer 0 at once", 0, s.out.indexer, 0);
            assertTrue(exit + ": no LOCK in the exit loop (the stack still moves)", s.out.blockerRetract);
            double t0 = s.sim.t;
            assertTrue(exit, s.runUntil(0.3, () -> !s.out.blockerRetract));
            assertTrue(exit + " locked after " + (s.sim.t - t0), s.sim.t - t0 <= ManualFeed.HOLD_CLOSE_MAX_S + s.sim.dt
                    + 1e-9);
            s.in.rb = false;
            s.run(1.0);
            assertFalse(exit + ": stays closed", s.out.blockerRetract);
            assertEquals(exit + ": kicker stays off while locked", 0, s.out.kicker, 0);
            assertTrue("at most the ball already on the coasting kicker", s.sim.fired <= fired + 1);
            s.clean();
        }
    }

    /** review round 2: released with the indexer already reading still - the LOCK still waits for the kicker's coast */
    @Test
    public void aStillIndexerAtReleaseStillWaitsForTheKickersCoast() {
        preload(4);
        tapX();
        assertTrue(runUntil(4, m::atSpeed));
        run(0.3);
        in.rb = true;
        assertTrue(runUntil(6, () -> sim.fired == 2 && out.kicker > 0));
        sim.idxForwardLimit = sim.idxTicks;                  // the stack stops (jammed) while the kicker still runs
        run(0.06);
        assertTrue(out.kicker > 0);
        double lastKick = sim.t;
        in.rb = false;
        assertTrue(runUntil(0.3, () -> !out.blockerRetract));
        double lockAfter = sim.t - lastKick;
        assertTrue("locked " + lockAfter + " s after the last kicker power", lockAfter >= ManualFeed.KICKER_COAST_S
                - 1e-9 && lockAfter <= ManualFeed.HOLD_CLOSE_MAX_S + 2 * sim.dt + 1e-9);
        clean();
    }

    /** review round 2: tap, release, re-press inside the open delay - no feed before 0.12 s after the FIRST unlock */
    @Test
    public void aTapReleaseRePressInsideTheOpenDelayNeverFeedsEarly() {
        preload(4);
        tapX();
        assertTrue(runUntil(4, m::atSpeed));
        run(0.3);
        in.rb = true;
        step();                                              // UNLOCK
        double unlock = sim.t;
        in.rb = false;
        step();                                              // release: CLOSING (the gate stays open)
        assertTrue(out.blockerRetract);
        in.rb = true;
        double[] feed = {Double.NaN};
        assertTrue(runUntil(1, () -> {
            if (Double.isNaN(feed[0]) && (out.indexer > 0 || out.kicker != 0)) {
                feed[0] = sim.t;
            }
            return sim.fired >= 1;
        }));
        assertTrue("first feed " + (feed[0] - unlock) + " s after the first unlock",
                feed[0] - unlock >= ManualFeed.OPEN_DELAY_S - 1e-9);
        in.rb = false;
        run(0.3);
        clean();
    }
}
