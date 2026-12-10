package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.logic.ManualFeed;
import org.junit.Test;

/**
 * 7 Dec (coach): MANUAL on SimRobot (coasting kicker / indexer, 1-loop-old encoder, 6.6 % flywheel dip per ball) with
 * the MANUAL geometry: ball 1 rests ON the kicker past the closed blocker pin, so the kicker - which runs by itself
 * whenever the flywheel is at speed - launches it as soon as the flywheel is at speed. RB TAP = SHOOT ALL.
 * Every step: no NaN, no blocker close on a running / coasting feed, no indexer JAM, kicker never far below speed.
 */
public class ManualSimTest {
    private final TeleOpConfig cfg = new TeleOpConfig();
    private final SimRobot sim = new SimRobot(cfg);
    private final ManualLogic m = new ManualLogic(cfg);
    private final TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
    private TeleOpLogic.Outputs out;
    /** every step: the kicker ran below MANUAL's at-speed threshold / the indexer fed with the flywheel out of band */
    private int kickBelowSpeed = 0, feedBelowSpeed = 0, everRetracted = 0;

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
        // 10 Dec: a SHOOT ALL feed that started at speed runs non-stop through the dips (by design)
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

    private void tap(boolean rb) {
        if (rb) {
            in.rb = true;
        } else {
            in.b = true;
        }
        step();
        in.rb = false;
        in.b = false;
        step();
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
    }

    @Test
    public void theKickerRunsByItselfOnlyAtSpeedAndLaunchesTheHeldBall1() {
        preload(2);
        run(1.0);
        assertEquals("flywheel off: kicker off", 0, out.kicker, 0);
        tapX();
        assertEquals(0, out.kicker, 0);
        assertTrue("ball 1 launches by itself once at speed",
                runUntil(4, () -> sim.fired == 1));
        assertTrue(m.atSpeed());
        assertEquals("no button: the blocker never opened", 0, everRetracted);
        assertEquals("ball 2 stays behind the closed pin", 1, sim.held());
        run(1.0);
        assertEquals(1, sim.fired);
        assertTrue("kicker keeps running at speed", out.kicker > 0);
        tap(false);                                          // B: flywheel off -> kicker off at once
        assertEquals(0, out.kicker, 0);
        clean();
    }

    @Test
    public void rbTapShootsOneToFourBallsThenTheBlockerCloses() {
        for (int n = 1; n <= 4; n++) {
            ManualSimTest s = new ManualSimTest();
            s.preload(n);
            s.tapX();
            assertTrue(n + ": ball 1 at speed", s.runUntil(4, () -> s.sim.fired == 1));
            s.run(0.3);
            s.tap(true);                                     // ONE tap, nothing held
            assertTrue(n + ": SHOOT ALL started", s.m.volley() || s.m.feed.state() != ManualFeed.State.IDLE);
            assertTrue(n + ": volley ends", s.runUntil(10, () -> !s.m.volley()
                    && s.m.feed.state() == ManualFeed.State.IDLE));
            assertEquals(n + " balls", n, s.sim.fired);
            assertEquals(0, s.sim.held());
            assertTrue(s.m.volleyEnd(), s.m.volleyEnd().startsWith("STACK EMPTY"));
            assertFalse(s.out.blockerRetract);
            assertTrue(s.m.lastButton(), s.m.lastButton().startsWith("RB -> SHOOT ALL ended: STACK EMPTY"));
            // a ball fired by the still-coasting kicker right after the one before is not always seen as its own dip
            assertTrue("dips " + s.m.shots(), s.m.shots() >= 1 && s.m.shots() <= n);
            s.clean();
        }
    }

    @Test
    public void rbTapBeforeTheFlywheelIsUpWaitsThenFeedsNonStopUntilTheVolleyEnds() {
        preload(4);
        tapX();
        tap(true);                                           // tapped at once: the feed waits for the speed
        assertTrue(m.volley());
        assertEquals(ManualFeed.State.IDLE, m.feed.state());
        double t0 = sim.t;
        double[] feedStart = {Double.NaN}, lastBall = {Double.NaN};
        int[] fired = {0}, off = {0};
        assertTrue(runUntil(10, () -> {
            if (Double.isNaN(feedStart[0]) && out.indexer > 0 && m.feed.state() == ManualFeed.State.FEED) {
                feedStart[0] = sim.t;
                assertTrue("the feed STARTS only at speed", m.atSpeed());
            }
            if (!Double.isNaN(feedStart[0]) && m.volley() && m.feed.state() == ManualFeed.State.FEED) {
                // every loop until the volley ends: indexer at the feed power, kicker on - no pause per ball
                if (out.indexer != m.feed.feedPower || out.kicker != m.feed.kickerPower) {
                    off[0]++;
                }
            }
            if (sim.fired != fired[0]) {
                fired[0] = sim.fired;
                lastBall[0] = sim.t;
            }
            return !m.volley() && m.feed.state() == ManualFeed.State.IDLE;
        }));
        assertEquals(4, sim.fired);
        assertEquals("loops without indexer / kicker during the volley feed", 0, off[0]);
        System.out.printf(java.util.Locale.US, "MANUAL SHOOT ALL 4 balls: tap -> feed start %.2f s, feed start -> "
                + "ball 4 out %.2f s, tap -> ball 4 %.2f s%n", feedStart[0] - t0, lastBall[0] - feedStart[0],
                lastBall[0] - t0);
        clean();
    }

    @Test
    public void atSpeedTheVolleyFiresFourBallsInAboutOneSecondOfFeeding() {
        preload(4);
        tapX();
        assertTrue(runUntil(4, () -> sim.fired == 1));       // held ball 1 launches by itself at speed
        assertTrue(runUntil(4, m::atSpeed));
        run(0.3);
        double tap = sim.t;
        tap(true);
        double[] feedStart = {Double.NaN};
        assertTrue(runUntil(6, () -> {
            if (Double.isNaN(feedStart[0]) && out.indexer > 0 && m.feed.state() == ManualFeed.State.FEED) {
                feedStart[0] = sim.t;
            }
            return sim.fired == 4;
        }));
        double tapToFeed = feedStart[0] - tap, feedToLast = sim.t - feedStart[0];
        System.out.printf(java.util.Locale.US, "MANUAL SHOOT ALL at speed: tap -> feed %.2f s (back-off %.2f + "
                + "dwell %.2f), balls 2-4 out %.2f s after the feed started%n", tapToFeed, ManualFeed.BACKOFF_S,
                ManualFeed.DWELL_S, feedToLast);
        assertEquals(ManualFeed.BACKOFF_S + ManualFeed.DWELL_S, tapToFeed, 0.1);
        assertTrue("balls 2-4 within 1.2 s of feeding: " + feedToLast, feedToLast <= 1.2);
        clean();
    }

    @Test
    public void rbAgainOrBStopsTheVolleyAndTheBlockerClosesSafely() {
        for (boolean useRb : new boolean[]{true, false}) {
            ManualSimTest s = new ManualSimTest();
            s.preload(4);
            s.tapX();
            assertTrue(s.runUntil(4, () -> s.sim.fired == 1));
            s.tap(true);
            assertTrue(s.runUntil(6, () -> s.sim.fired == 2));
            s.tap(useRb);
            int fired = s.sim.fired;
            assertFalse(s.m.volley());
            assertTrue(s.m.volleyEnd(), s.m.volleyEnd().contains(useRb ? "RB" : "B"));
            assertTrue(s.runUntil(1.0, () -> !s.out.blockerRetract));
            s.run(2.0);
            assertFalse("stays closed", s.out.blockerRetract);
            assertTrue("at most the ball already on the coasting kicker", s.sim.fired <= fired + 1);
            if (useRb) {
                assertTrue("flywheel kept: the kicker runs again at speed", s.out.kicker > 0);
            } else {
                assertEquals(0, s.out.shooterRpm, 0);
            }
            s.clean();
        }
    }
}
