package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.ManualFeed;
import org.junit.Test;

/** the MANUAL (backup) TeleOp brain: the common button map and the "Last button" answers */
public class ManualLogicTest {
    private static final double EPS = 1e-9;
    private final ManualLogic m = new ManualLogic(new TeleOpConfig());
    private final TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
    private TeleOpLogic.Outputs out;
    private double t = 0;

    public ManualLogicTest() {
        in.hasShooter = in.hasIndexer = in.hasRollers = in.hasKicker = in.hasBlocker = in.hasScoop = in.hasTurret = true;
        in.turretDeg = 0;
        in.shooterRpm = 0;
        step();
    }

    /** the indexer power the guard really sent last loop (null = what the logic commanded, as a healthy guard) */
    private Double sentOverride = null;

    private void step() {
        in.t = t;
        in.idxSent = sentOverride != null ? sentOverride : out == null ? 0 : out.indexer;
        out = m.update(in, Double.NaN);
        t += 0.02;
    }

    @Test
    public void aFaultEndsTheVolleyAndClearingItNeverResumesIt() {
        in.x = true;
        step();
        in.x = false;
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        run(0.3);
        tapRb();
        run(0.8);
        assertEquals(ManualFeed.State.FEED, m.feed.state());
        in.shooterFault = "SHOOTER FAULT: test";
        step();
        assertFalse(m.volley());
        in.y = true;                                         // Y clears it (the OpMode resets the guard)
        step();
        in.y = false;
        in.shooterFault = null;
        for (int i = 0; i < 150; i++) {
            step();
            assertFalse("no resume without a fresh RB tap", m.volley());
            assertEquals(0, out.indexer, EPS);
        }
        assertEquals(ManualFeed.State.IDLE, m.feed.state());
        assertFalse(out.blockerRetract);
        tapRb();
        assertTrue(m.volley());
    }

    @Test
    public void guardOffRetryTimeIsNotCreditedToTheNoBallFallback() {
        in.x = true;
        step();
        in.x = false;
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        run(0.3);
        tapRb();
        while (m.feed.state() != ManualFeed.State.FEED) {
            step();
        }
        double sentS = 0;
        for (int i = 0; m.volley() && i < 400; i++) {
            // 0.5 s fed, then the guard is OFF / retrying for 1.0 s (sends 0, no latched JAM), then fed again
            sentOverride = i >= 25 && i < 75 ? 0.0 : null;
            boolean sending = out.indexer > 0 && sentOverride == null;
            step();
            if (sending && m.volley()) {
                sentS += 0.02;
            }
        }
        assertTrue(m.volleyEnd(), m.volleyEnd().startsWith("STACK EMPTY"));
        assertEquals("1.5 s of power really sent", ManualLogic.NO_DIP_FEED_S, sentS, 0.041);
    }

    private void run(double s) {
        for (int i = 0; i < Math.round(s / 0.02); i++) {
            step();
        }
    }

    /** RB released (if held), one loop pressed, released */
    private void tapRb() {
        in.rb = false;
        step();
        in.rb = true;
        step();
        in.rb = false;
    }

    @Test
    public void rbStoresWithTheTurretHarnessUnpluggedAndSaysWhyItCannotShoot() {
        in.hasShooter = in.hasKicker = in.hasBlocker = in.hasTurret = false;
        in.x = true;
        step();
        in.x = false;
        step();
        assertTrue(m.lastButton(), m.lastButton().startsWith("X -> flywheel ON NEAR - can't spin: shooter not"));
        in.rb = true;
        step();
        assertEquals(ManualLogic.PACK_POWER, out.indexer, EPS);
        assertFalse(out.blockerRetract);
        assertTrue(m.lastButton(), m.lastButton().startsWith("RB -> indexer IN (store) - can't shoot: shooter not"));
    }

    @Test
    public void rbStoresUntilTheFlywheelIsAtSpeedThenShootsAndADeadShooterIsNamed() {
        in.x = true;
        step();
        in.x = false;
        assertEquals(ManualLogic.RPM_PRESETS[0], out.shooterRpm, EPS);
        in.rb = true;
        run(2.5);                                            // the flywheel does not turn (not connected)
        assertEquals("a SHOOT press never stores (review round 2)", 0, out.indexer, EPS);
        assertEquals(ManualFeed.State.IDLE, m.feed.state());
        assertTrue(m.lastButton(), m.lastButton().contains("shooter not connected?"));
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];          // at speed: SHOOT ALL starts (RB held = a tap)
        run(0.3);                                            // the speed settles (0.15 s), then the back-off
        assertTrue(out.indexer < 0 || out.blockerRetract);   // back-off, then the blocker opens
        run(0.6);
        assertEquals(ManualFeed.State.FEED, m.feed.state());
        assertTrue(out.kicker > 0 && out.indexer > 0 && out.blockerRetract);
        assertTrue(m.lastButton(), m.lastButton().startsWith("RB -> SHOOT ALL: feeding"));
        in.rb = false;
        in.b = true;                                         // B: flywheel off + clear faults
        step();
        assertEquals(0, out.shooterRpm, EPS);
        assertTrue(out.clearFaults);
        assertEquals(0, out.kicker, EPS);
    }

    @Test
    public void rbHeldWithTheFlywheelOffStoresAndNeverOpensTheBlocker() {
        in.shooterRpm = 0;
        in.rb = true;
        for (int i = 0; i < 150; i++) {
            step();
            assertEquals(ManualLogic.PACK_POWER, out.indexer, EPS);
            assertFalse(out.blockerRetract);
            assertEquals(0, out.kicker, EPS);
        }
        assertFalse(m.volley());
        assertEquals(ManualFeed.State.IDLE, m.feed.state());
        assertTrue(m.lastButton(), m.lastButton().startsWith("RB -> indexer IN (store) - X = flywheel ON, then tap RB"));
    }

    @Test
    public void theKickerRunsByItselfOnlyAtSpeedAndStopsInADipOrADrop() {
        in.x = true;
        step();
        in.x = false;
        double target = ManualLogic.RPM_PRESETS[0];
        in.shooterRpm = 0.9 * target;
        run(1.0);
        assertEquals("below speed", 0, out.kicker, EPS);
        in.shooterRpm = target;
        step();
        assertEquals("never before the speed has settled", 0, out.kicker, EPS);
        run(0.3);
        assertTrue("by itself, no button", out.kicker > 0);
        assertFalse(out.blockerRetract);
        assertEquals(0, out.indexer, EPS);
        in.shooterRpm = 0.93 * target;                       // a drop out of the band
        step();
        assertEquals(0, out.kicker, EPS);
        in.shooterRpm = target;
        run(0.3);
        assertTrue("resumes", out.kicker > 0);
        in.a = true;                                         // scoop swing: kicker off
        step();
        in.a = false;
        assertEquals(0, out.kicker, EPS);
        run(0.2);
        assertEquals(0, out.kicker, EPS);
    }

    @Test
    public void rbTapRunsTheVolleyByItselfUntilNoBallComesThenCloses() {
        in.x = true;
        step();
        in.x = false;
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        run(0.3);
        tapRb();
        assertTrue(m.volley());
        assertTrue(m.lastButton(), m.lastButton().contains("RB again / B = stop"));
        run(1.0);
        assertEquals("feeds with nothing held", ManualFeed.State.FEED, m.feed.state());
        assertTrue(out.indexer > 0 && out.kicker > 0 && out.blockerRetract);
        // no encoder, no dip: STACK EMPTY after NO_DIP_FEED_S of feeding, then the blocker closes
        assertTrue(runUntilIdle(4));
        assertFalse(m.volley());
        assertTrue(m.volleyEnd(), m.volleyEnd().startsWith("STACK EMPTY"));
        assertFalse(out.blockerRetract);
        assertTrue(m.lastButton(), m.lastButton().startsWith("RB -> SHOOT ALL ended: STACK EMPTY"));
    }

    @Test
    public void theVolleyEndsByIndexerTravelWithTheEncoder() {
        in.x = true;
        step();
        in.x = false;
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        in.idxTicks = 0;
        run(0.3);
        tapRb();
        double start = t;
        while (m.volley() && t - start < 4) {
            if (out.indexer > 0) {
                in.idxTicks += 40;                           // the indexer moves, no ball leaves
            }
            step();
        }
        assertEquals("STACK EMPTY", m.volleyEnd());
        assertTrue("well before the no-dip timeout", t - start < 0.7 + ManualLogic.NO_DIP_FEED_S);
    }

    @Test
    public void aVolleyPausedBelowSpeedEndsAtTheHardCapAndBStopsOne() {
        in.x = true;
        step();
        in.x = false;
        double target = ManualLogic.RPM_PRESETS[0];
        in.shooterRpm = target;
        run(0.3);
        tapRb();
        run(0.8);
        assertEquals(ManualFeed.State.FEED, m.feed.state());
        in.shooterRpm = 0.8 * target;                        // below the non-stop hold floor: the feed pauses
        run(1.0);
        assertEquals(0, out.indexer, EPS);
        assertEquals(0, out.kicker, EPS);
        assertTrue(m.lastButton(), m.lastButton().startsWith("RB -> SHOOT ALL paused: flywheel"));
        assertTrue(runUntilIdle(ManualLogic.VOLLEY_MAX_S));
        assertTrue(m.volleyEnd(), m.volleyEnd().startsWith("max time"));
        // B stops a running one
        in.shooterRpm = target;
        run(0.5);
        tapRb();
        run(0.8);
        assertTrue(m.feed.state() != ManualFeed.State.IDLE);
        in.b = true;
        step();
        in.b = false;
        assertFalse(m.volley());
        assertEquals(0, out.kicker, EPS);
        assertEquals(0, out.indexer, EPS);
        assertTrue(runUntilIdle(1));
        assertEquals("stopped by B", m.volleyEnd());
    }

    private boolean runUntilIdle(double maxS) {
        for (int i = 0; i < Math.round(maxS / 0.02) + 5; i++) {
            step();
            if (!m.volley() && m.feed.state() == ManualFeed.State.IDLE) {
                return true;
            }
        }
        return false;
    }

    @Test
    public void anRbPressMadeWithTheFlywheelOffNeverBecomesAVolleyAndStopsStoringAtX() {
        in.rb = true;                                        // pressed with the flywheel off: store
        step();
        assertEquals(ManualLogic.PACK_POWER, out.indexer, EPS);
        in.x = true;
        step();
        in.x = false;
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        for (int i = 0; i < 100; i++) {
            step();
            assertFalse("no volley from the held store press", m.volley());
            assertFalse(out.blockerRetract);
            assertEquals("review 10 Dec: no store with the flywheel ON", 0, out.indexer, EPS);
        }
        in.rb = false;
        step();
        assertEquals(0, out.indexer, EPS);
        assertFalse(m.volley());
        tapRb();                                             // a fresh press with the flywheel on = SHOOT ALL
        assertTrue(m.volley());
    }

    /** flywheel ON and at speed, settled */
    private void atSpeed() {
        in.x = true;
        step();
        in.x = false;
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        run(0.3);
    }

    @Test
    public void reviewBPlusRbAtSpeedStoresOnlyOnceTheWheelIsMeasuredSpunDown() {
        atSpeed();                                           // 2600 RPM
        in.b = true;                                         // B and RB in the same loop: target 0, wheel still at 2600
        in.rb = true;
        step();
        in.b = false;
        assertEquals(0, out.shooterRpm, EPS);
        assertEquals("no store at 2600 RPM measured", 0, out.indexer, EPS);
        in.shooterRpm = 1000;
        run(0.2);
        assertEquals("still spinning down: no store", 0, out.indexer, EPS);
        assertTrue(m.lastButton(), m.lastButton().contains("flywheel still turning"));
        in.shooterRpm = Double.NaN;                          // invalid reading: no store
        run(0.2);
        assertEquals(0, out.indexer, EPS);
        in.shooterRpm = ManualLogic.STORE_MAX_RPM - 50;      // measured below the store limit: store
        run(0.1);
        assertEquals(ManualLogic.PACK_POWER, out.indexer, EPS);
        assertFalse(out.blockerRetract);
    }

    /** one loop whose motor writes really go out {@code writeDelay} s after the loop start (as the OpMode reports) */
    private void stepWritten(double writeDelay) {
        double t0 = t;
        step();
        m.feedWritten(t0 + writeDelay);
    }

    /** volley stopped by B with a noisy encoder, gate HELD OPEN, LB reversing (every write 75 ms late) */
    private void heldOpenAndReversing() {
        atSpeed();
        tapRb();
        run(0.8);
        in.idxVel = 300;
        in.b = true;
        stepWritten(0.075);
        in.b = false;
        for (int i = 0; i < 60; i++) {
            stepWritten(0.075);
        }
        assertTrue(m.feed.heldOpen());
        in.lb = true;
        for (int i = 0; i < 10; i++) {
            stepWritten(0.075);
        }
        assertEquals(-ManualLogic.UNJAM_POWER, out.indexer, EPS);
    }

    @Test
    public void reviewAfterLbReleaseTheStillWindowStartsAtTheRealZeroWrite() {
        heldOpenAndReversing();
        in.idxVel = 0;                                       // reads still - under reverse power still applied
        in.lb = false;
        double release = t;
        stepWritten(0.075);                                  // the zero power really goes out at release + 0.075
        assertEquals(0, out.indexer, EPS);
        double zeroWrite = release + 0.075;
        while (t - zeroWrite < 0.29) {
            stepWritten(0.075);
            assertTrue("no LOCK " + (t - 0.02 - zeroWrite) + " s after the zero write", out.blockerRetract);
        }
        run(0.06);
        assertFalse("closes 0.3 s after the zero write", out.blockerRetract);
    }

    @Test
    public void reviewTheCloseUsesTheIndexerSampleTimeNotTheLoopStart() {
        heldOpenAndReversing();
        in.lb = false;
        in.idxVel = 0;
        double rel = t;
        for (int i = 0; i < 18; i++) {                       // loops rel .. rel + 0.34
            in.idxT = t + (i >= 5 ? 0.15 : 0.0);             // from loop 5 a slow read delays every sample 150 ms
            step();
        }
        assertTrue("the 170 ms sample gap restarted the window (loop times would have closed at +0.30)",
                out.blockerRetract);
        for (int i = 0; i < 5; i++) {                        // .. rel + 0.44: 0.3 s of samples after the gap
            in.idxT = t + 0.15;
            step();
        }
        assertFalse(out.blockerRetract);
        assertTrue(t - rel > 0.4);
        in.idxT = Double.NaN;
    }

    @Test
    public void reviewOnlyTheFailedHubsSamplesAreInvalid() {
        // the shooter's hub read fails every loop, the indexer's hub is healthy: the gate still closes on time
        atSpeed();
        tapRb();
        run(0.8);
        assertEquals(ManualFeed.State.FEED, m.feed.state());
        in.idxVel = 0;
        tapRb();                                             // stop, the feed is still
        double stop = t;
        while (out.blockerRetract && t - stop < 0.6) {
            in.idxValid = true;
            in.shooterReadFailed();
            step();
        }
        assertFalse("the healthy indexer hub's still samples close the gate", out.blockerRetract);
        assertTrue(t - stop < 0.45);
        // the indexer's hub fails, the shooter's is healthy and reads 100 RPM after B: the RB store goes on
        in.b = true;
        step();
        in.b = false;
        run(0.4);
        in.rb = true;
        for (int i = 0; i < 5; i++) {
            in.shooterRpm = 100;
            in.indexerReadFailed();
            step();
        }
        assertEquals(ManualLogic.PACK_POWER, out.indexer, EPS);
        in.idxValid = true;
    }

    @Test
    public void reviewAFailedBulkReadsZerosAreNoSpinDownForTheStore() {
        atSpeed();                                           // 2600 RPM
        in.b = true;                                         // B + RB in one loop ...
        in.rb = true;
        in.shooterRpm = 0;                                   // ... whose bulk read FAILED: the SDK placeholder reads 0
        in.bulkReadFailed();
        step();
        in.b = false;
        assertEquals("a placeholder 0 RPM is not a spun-down wheel", 0, out.indexer, EPS);
        for (int i = 0; i < 10; i++) {                       // real readings again: still 2600, then a failed one
            in.idxValid = true;
            in.shooterRpm = i == 5 ? 0 : ManualLogic.RPM_PRESETS[0];
            if (i == 5) {
                in.bulkReadFailed();
            }
            step();
            assertEquals(0, out.indexer, EPS);
        }
        in.idxValid = true;
        in.shooterRpm = 100;                                 // a REAL reading below STORE_MAX_RPM: store
        step();
        assertEquals(ManualLogic.PACK_POWER, out.indexer, EPS);
    }

    @Test
    public void reviewAFailedBulkReadRestartsTheGateStillWindow() {
        atSpeed();
        tapRb();
        run(0.8);
        assertEquals(ManualFeed.State.FEED, m.feed.state());
        in.idxVel = 300;
        tapRb();                                             // RB again: stop, the feed still moving
        run(0.1);
        in.idxVel = 0;                                       // still ...
        run(0.2);
        in.bulkReadFailed();                                 // ... one failed read (placeholder zeros) ...
        step();
        in.idxValid = true;
        in.idxVel = 0;
        in.idxTicks = Double.NaN;
        double firstValid = t;                               // ... the window restarts at the next valid sample
        while (t - firstValid < 0.29) {
            step();
            assertTrue("no LOCK before 0.3 s of VALID still samples", out.blockerRetract);
        }
        run(0.04);
        assertFalse(out.blockerRetract);
    }

    @Test
    public void reviewLbReversesTheIndexerWhileTheGateIsHeldOpenAndTheStillCheckRestarts() {
        atSpeed();
        tapRb();
        run(0.8);
        assertEquals(ManualFeed.State.FEED, m.feed.state());
        in.idxVel = 300;                                     // a noisy encoder: always "moving"
        in.b = true;                                         // B stops the volley (flywheel off)
        step();
        in.b = false;
        run(1.2);
        assertTrue(m.feed.heldOpen());
        in.lb = true;
        for (int i = 0; i < 10; i++) {
            step();
            assertEquals("LB reverses while held open", -ManualLogic.UNJAM_POWER, out.indexer, EPS);
            assertEquals("kicker off", 0, out.kicker, EPS);
            assertTrue(out.blockerRetract);
        }
        in.idxVel = 0;                                       // the encoder now reads still - LB still held
        run(0.5);
        assertTrue("no close while LB reverses", out.blockerRetract);
        in.lb = false;                                       // released: the still check starts again from here
        run(0.26);
        assertTrue("0.3 s still after the release not yet over", out.blockerRetract);
        assertEquals(0, out.indexer, EPS);
        run(0.1);
        assertFalse("closes after 0.3 s still", out.blockerRetract);
        assertEquals(ManualFeed.State.IDLE, m.feed.state());
    }

    @Test
    public void reviewRbPressedUnderLbThenLbReleasedNeverStoresIntoTheLockedGate() {
        atSpeed();
        in.lb = true;
        step();
        in.rb = true;                                        // RB pressed while LB is held: no volley starts
        step();
        assertFalse(m.volley());
        in.lb = false;                                       // LB released, RB still held
        for (int i = 0; i < 50; i++) {
            step();
            assertFalse(out.blockerRetract);
            assertEquals("no 0.4 store into the locked gate at speed", 0, out.indexer, EPS);
        }
        assertTrue(m.lastButton(), m.lastButton().contains("no store with the flywheel ON"));
        tapRb();                                             // a real tap: the volley opens the gate first
        assertTrue(m.volley());
        for (int i = 0; i < 40 && !out.blockerRetract; i++) {
            assertTrue("no forward feed before the gate opens", out.indexer <= 0);
            step();
        }
        assertTrue(out.blockerRetract);
    }

    @Test
    public void reviewLbPausesTheVolleysKickerToo() {
        atSpeed();
        tapRb();
        run(0.8);
        assertEquals(ManualFeed.State.FEED, m.feed.state());
        assertTrue(out.kicker > 0 && out.indexer > 0);
        in.lb = true;
        for (int i = 0; i < 20; i++) {
            step();
            assertEquals("indexer paused", 0, out.indexer, EPS);
            assertEquals("kicker paused: no launch", 0, out.kicker, EPS);
        }
        in.lb = false;
        run(0.3);
        assertTrue("resumes at speed", out.kicker > 0 && out.indexer > 0);
    }

    @Test
    public void reviewRbStopWithAFeedThatKeepsMovingHoldsTheGateOpenUntilStill() {
        atSpeed();
        tapRb();
        run(0.8);
        assertEquals(ManualFeed.State.FEED, m.feed.state());
        in.idxVel = 300;                                     // the feed keeps moving (coasting stack / noisy encoder)
        tapRb();                                             // RB again = stop
        assertFalse(m.volley());
        for (int i = 0; i < 100; i++) {                      // 2 s, well past the 1 s close limit
            step();
            assertTrue("never LOCK on a moving feed", out.blockerRetract);
            assertEquals(0, out.indexer, EPS);
            assertEquals(0, out.kicker, EPS);
        }
        assertTrue(out.warnings.toString(), out.warnings.toString().contains("GATE HELD OPEN: feed still moving"));
        in.idxVel = 0;                                       // still: the close is retried and happens
        run(0.4);
        assertFalse(out.blockerRetract);
        assertEquals(ManualFeed.State.IDLE, m.feed.state());
        assertFalse(out.warnings.toString().contains("GATE HELD OPEN"));
    }

    @Test
    public void aVolleyWaitingForSpeedEndsAtItsAbsoluteDeadline() {
        in.x = true;
        step();
        in.x = false;
        in.shooterRpm = 0.5 * ManualLogic.RPM_PRESETS[0];    // never at speed
        tapRb();
        assertTrue(m.volley());
        double t0 = t - 0.02;                                // the press loop
        while (m.volley() && t - t0 < ManualLogic.VOLLEY_MAX_S + 1) {
            step();
            assertEquals(ManualFeed.State.IDLE, m.feed.state());
        }
        assertFalse(m.volley());
        assertEquals(ManualLogic.VOLLEY_MAX_S, t - 0.02 - t0, 0.03);
        assertTrue(m.volleyEnd(), m.volleyEnd().startsWith("max time"));
    }

    @Test
    public void afterADipTheKickerWaitsForAFullStretchAtSpeed() {
        in.x = true;
        step();
        in.x = false;
        double target = ManualLogic.RPM_PRESETS[0];
        in.shooterRpm = target;
        run(0.4);
        assertTrue(out.kicker > 0);
        in.shooterRpm = 0.955 * target;                      // a ball: a 4.5 % dip, still above 95 %
        step();
        step();
        assertEquals("dip seen", 1, m.shots());
        assertEquals(0, out.kicker, EPS);
        in.shooterRpm = target;                              // back at once: one good sample is not enough
        double back = t;
        while (t - back < ManualLogic.IN_BAND_S - 0.02 - EPS) {
            step();
            assertEquals("waits " + (t - back), 0, out.kicker, EPS);
        }
        run(0.1);
        assertTrue(out.kicker > 0);
        in.r3 = true;                                        // a new preset restarts the stretch
        step();
        in.r3 = false;
        in.shooterRpm = ManualLogic.RPM_PRESETS[1];
        assertEquals(0, out.kicker, EPS);
    }

    @Test
    public void withAnAdvancingEncoderOnlyTheDistanceEndsTheVolley() {
        in.x = true;
        step();
        in.x = false;
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        in.idxTicks = 0;
        run(0.3);
        tapRb();
        double feedS = 0;
        while (m.volley() && feedS < 5) {
            if (out.indexer > 0) {
                in.idxTicks += 9;                            // 450 ticks/s forward, no ball
                feedS += 0.02;
            }
            step();
        }
        assertEquals("STACK EMPTY", m.volleyEnd());
        assertTrue("not the 1.5 s fallback: " + feedS, feedS > ManualLogic.NO_DIP_FEED_S + 0.5);
        assertTrue(feedS >= m.emptyTravelTicks() / 450 - 0.05);
    }

    @Test
    public void aShootPressNeverStoresEvenAfterItsDeadline() {
        in.x = true;
        step();
        in.x = false;
        in.shooterRpm = 0.5 * ManualLogic.RPM_PRESETS[0];    // never at speed: the volley waits
        in.rb = true;                                        // a SHOOT press, held
        step();
        assertTrue(m.volley());
        while (m.volley()) {
            step();
            assertEquals("waiting: no store", 0, out.indexer, EPS);
        }
        run(1.0);
        assertEquals("timed out, still held: no store", 0, out.indexer, EPS);
        in.rb = false;
        in.b = true;                                         // flywheel off
        step();
        in.b = false;
        step();
        in.shooterRpm = 0;                                   // spun down (review: store needs < STORE_MAX_RPM)
        in.rb = true;                                        // a fresh press with the flywheel off = store
        step();
        assertEquals(ManualLogic.PACK_POWER, out.indexer, EPS);
    }

    @Test
    public void repeatedEncoderSamplesBetweenAdvancesDoNotTripTheFallback() {
        in.x = true;
        step();
        in.x = false;
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        in.idxTicks = 0;
        run(0.3);
        tapRb();
        int feedLoops = 0;
        while (m.volley() && feedLoops < 400) {
            if (out.indexer > 0 && ++feedLoops % 3 == 0) {
                in.idxTicks += 18;                           // a new reading every 60 ms, repeated in between
            }
            step();
        }
        assertEquals("STACK EMPTY", m.volleyEnd());
        assertTrue("ended by the distance: " + in.idxTicks, in.idxTicks >= m.emptyTravelTicks() - 18);
    }

    /** one loop at an explicit time (unequal loop intervals) */
    private void stepAt(double tt) {
        t = tt;
        step();
    }

    @Test
    public void theNoBallFallbackCountsOnlyFromTheRealForwardWrite() {
        double tt = 0.02;
        in.x = true;
        stepAt(tt);
        in.x = false;
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        for (int i = 0; i < 20; i++) {
            stepAt(tt += 0.02);
        }
        in.rb = true;
        stepAt(tt += 0.02);
        in.rb = false;
        while (m.feed.state() != ManualFeed.State.FEED) {
            stepAt(tt += 0.02);
        }
        // each feed loop's forward write goes out 40 ms late; LB pauses it 50 ms after the loop: 10 ms of real power
        while (m.volley() && tt < 20) {
            in.lb = false;
            stepAt(tt);
            m.feedWritten(tt + 0.04);
            in.lb = true;
            stepAt(tt += 0.05);
            m.feedWritten(tt);
            tt += 0.01;
        }
        assertTrue(m.volleyEnd(), m.volleyEnd().startsWith("max time"));
    }

    @Test
    public void theNoBallFallbackCreditsOnlyIntervalsThatRanUnderForwardPower() {
        for (boolean shortFeeds : new boolean[]{true, false}) {
            ManualLogicTest h = new ManualLogicTest();
            ManualLogic ml = h.m;
            double tt = 0.02;
            h.in.x = true;
            h.stepAt(tt);
            h.in.x = false;
            h.in.shooterRpm = ManualLogic.RPM_PRESETS[0];
            for (int i = 0; i < 20; i++) {
                h.stepAt(tt += 0.02);
            }
            h.in.rb = true;
            h.stepAt(tt += 0.02);
            h.in.rb = false;
            while (ml.feed.state() != ManualFeed.State.FEED) {
                h.stepAt(tt += 0.02);
            }
            // feed for `on` s, pause (LB) for `off` s, alternating; no encoder, no dip
            double on = shortFeeds ? 0.01 : 0.05, off = shortFeeds ? 0.05 : 0.01, fedS = 0;
            while (ml.volley() && tt < 20) {
                h.in.lb = false;
                h.stepAt(tt);
                boolean feeding = h.out.indexer > 0;
                h.in.lb = true;
                h.stepAt(tt += on);
                if (feeding) {
                    fedS += on;
                }
                tt += off;
            }
            String end = ml.volleyEnd();
            if (shortFeeds) {
                assertTrue(end + " after " + fedS + " s of forward power", end.startsWith("max time"));
            } else {
                assertTrue(end, end.startsWith("STACK EMPTY"));
                assertEquals("1.5 s of forward power", ManualLogic.NO_DIP_FEED_S, fedS, on + 1e-6);
            }
        }
    }

    @Test
    public void dpadDrivesBackPlusDpadTurnsTheTurretR3CyclesThePreset() {
        in.up = true;
        step();
        for (double p : out.drive) {
            assertEquals(DpadDrive.DPAD_SPEED, Math.abs(p), 1e-6);
        }
        in.up = false;
        step();
        in.back = true;
        in.right = true;
        step();
        assertEquals(ManualLogic.TURRET_POWER, out.turretPower, EPS);
        for (double p : out.drive) {
            assertEquals("BACK + D-pad does not drive", 0, p, EPS);
        }
        in.turretDeg = ManualLogic.TURRET_RANGE_DEG;
        step();
        assertEquals("cable-loop limit", 0, out.turretPower, EPS);
        in.back = in.right = false;
        step();
        in.r3 = true;
        step();
        in.r3 = false;
        step();
        assertEquals(1, m.preset());
        assertTrue(m.lastButton(), m.lastButton().startsWith("R3 -> RPM preset MID"));
        in.start = true;
        step();
        in.start = false;
        step();
        assertTrue(m.lastButton(), m.lastButton().startsWith("START -> nothing in MANUAL"));
    }

    @Test
    public void aDeploysOnTheFirstPressAndThePwmGoesOffOnlyAfterTheWholeSwing() {
        in.a = true;
        step();
        in.a = false;
        assertEquals(ScoopControl.Cmd.DEPLOY, out.scoop);
        assertTrue(m.lastButton(), m.lastButton().startsWith("A -> scoop OUT"));
        boolean off = false;
        double offT = Double.NaN, t0 = t - 0.02;
        for (int i = 0; i < 100 && !off; i++) {
            step();
            if (out.scoop == ScoopControl.Cmd.PWM_OFF) {
                off = true;
                offT = t - 0.02 - t0;
            }
        }
        assertTrue(off);
        assertTrue("never before SCOOP_PWM_OFF_S", offT >= LR1Config.SCOOP_PWM_OFF_S - EPS);
        in.a = true;
        step();
        assertEquals(ScoopControl.Cmd.STOW, out.scoop);
    }

    @Test
    public void aDpadHeldForTheTurretNeverDrivesWhenBackIsReleasedFirst() {
        in.back = true;
        in.left = true;
        step();
        assertEquals(-ManualLogic.TURRET_POWER, out.turretPower, EPS);
        in.back = false;                                     // BACK let go first, D-pad left still held
        step();
        for (double p : out.drive) {
            assertEquals("no full-speed drive from the turret's D-pad", 0, p, EPS);
        }
        assertEquals(0, out.turretPower, EPS);
        in.left = false;
        step();
        in.left = true;                                      // a fresh press drives
        step();
        assertEquals(DpadDrive.DPAD_SPEED, Math.abs(out.drive[0]), 1e-6);
    }

    @Test
    public void theIndexerWaitsForTheBlockerToCloseAfterAVolley() {
        in.x = true;
        step();
        in.x = false;
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        in.rb = true;
        run(1.0);
        assertEquals(ManualFeed.State.FEED, m.feed.state());
        tapRb();                                             // 7 Dec: RB again = stop SHOOT ALL
        in.lb = true;                                        // LB held through the close
        double closeT = Double.NaN;
        for (int i = 0; i < 60; i++) {
            step();
            if (Double.isNaN(closeT) && !out.blockerRetract) {
                closeT = t - 0.02;
            }
            if (!Double.isNaN(closeT) && t - 0.02 - closeT < ManualFeed.CLOSE_S - EPS) {
                assertEquals("no indexer while the blocker gets down", 0, out.indexer, EPS);
            }
        }
        assertFalse(Double.isNaN(closeT));
        assertEquals(-ManualLogic.UNJAM_POWER, out.indexer, EPS);
    }

    @Test
    public void noShotStartsWhileTheScoopSwings() {
        in.x = true;
        step();
        in.x = false;
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        step();
        in.a = true;                                         // scoop OUT
        step();
        in.a = false;
        in.rb = true;
        for (int i = 0; i < 10; i++) {
            step();
            assertTrue(m.scoop.moving());
            assertEquals(ManualFeed.State.IDLE, m.feed.state());
            assertEquals(0, out.kicker, EPS);
            assertEquals(0, out.indexer, EPS);
            assertFalse(out.blockerRetract);
        }
    }

    @Test
    public void rbRePressedAtSpeedRightAfterACloseDoesNotReopenTheBlocker() {
        in.x = true;
        step();
        in.x = false;
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        in.rb = true;
        run(1.0);
        assertEquals(ManualFeed.State.FEED, m.feed.state());
        tapRb();                                             // stop SHOOT ALL
        for (int i = 0; i < 40 && out.blockerRetract; i++) {
            step();
        }
        assertFalse("close commanded", out.blockerRetract);
        double closeT = t - 0.02;
        in.rb = true;                                        // re-pressed 20 ms after the close: a new SHOOT ALL
        while (t - closeT < ManualFeed.CLOSE_S - 0.02 - EPS) {
            step();
            assertEquals(ManualFeed.State.IDLE, m.feed.state());
            assertFalse("no reopen while the blocker gets down", out.blockerRetract);
            assertEquals(0, out.indexer, EPS);
        }
        run(0.1);
        assertTrue("after the settle the shot may start", m.feed.state() != ManualFeed.State.IDLE);
    }

    @Test
    public void theSettleCountsFromTheRealBlockerWriteNotTheLoopStart() {
        in.x = true;
        step();
        in.x = false;
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        in.rb = true;
        run(1.0);
        tapRb();
        for (int i = 0; i < 40 && out.blockerRetract; i++) {
            step();
        }
        double loopT = t - 0.02;
        m.blockerWritten(loopT + 0.15);                      // a slow loop: CLOSE really went out 150 ms later
        in.lb = true;
        while (t < loopT + 0.15 + ManualFeed.CLOSE_S - EPS) {
            step();
            assertEquals("no indexer until 0.3 s after the real write", 0, out.indexer, EPS);
        }
        run(0.04);
        assertEquals(-ManualLogic.UNJAM_POWER, out.indexer, EPS);
    }


    @Test
    public void aShooterFaultShowsItsDiagnosisAndYReArmsTheFlywheelWithoutX() {
        in.x = true;
        step();
        in.x = false;
        run(0.5);
        in.shooterFault = "SHOOTER NO SPEED: ... -> NO CURRENT";       // the OpMode's guard tripped
        in.shooterDiag = org.firstinspires.ftc.teamcode.lr1.logic.ShooterGuard.Diagnosis.POWER_CABLE.label;
        step();
        assertEquals(0, out.shooterRpm, EPS);
        assertTrue(m.lastButton(), m.lastButton().startsWith("SHOOTER FAULT -> shooter FAULT: NO CURRENT = POWER CABLE"
                + " (M-SHO)"));
        assertTrue(out.warnings.toString(), out.warnings.get(0).startsWith("SHOOTER NO SPEED"));
        run(0.5);
        in.y = true;                                         // cable reseated: tap Y
        step();
        in.y = false;
        assertTrue(out.clearFaults);
        assertTrue(m.lastButton(), m.lastButton().equals("Y -> faults cleared - shooter re-armed: spins up again"));
        in.shooterFault = in.shooterDiag = null;             // the OpMode reset the guard
        step();
        assertEquals("spins up again, no X", ManualLogic.RPM_PRESETS[0], out.shooterRpm, EPS);
    }

    @Test
    public void dpadTurnsWithTheRightStickRampsDownOnReleaseAndStopsAtOnceOnB() {
        in.up = true;
        in.rx = 1;                                           // 8 Dec: rotation works while the D-pad is held
        step();
        double c = -m.cfg.turnScale;
        double max = Math.max(1, DpadDrive.DPAD_SPEED + Math.abs(c));
        assertEquals((DpadDrive.DPAD_SPEED - c) / max, out.drive[0], 1e-9);   // robot-centric: FL
        assertEquals((DpadDrive.DPAD_SPEED + c) / max, out.drive[1], 1e-9);
        in.rx = 0;
        step();
        in.up = false;                                       // release: 0.3 s ramp, the right stick still turns
        step();
        assertEquals(DpadDrive.DPAD_SPEED, out.drive[0], 1e-9);
        step();
        step();
        assertEquals(DpadDrive.DPAD_SPEED * (1 - 0.04 / DpadDrive.DPAD_STOP_S), out.drive[0], 1e-6);
        in.rx = 1;
        step();
        double r = 1 - 0.06 / DpadDrive.DPAD_STOP_S;
        double fl = DpadDrive.DPAD_SPEED * r - c, fr = DpadDrive.DPAD_SPEED * r + c;
        double mx = Math.max(1, Math.max(Math.abs(fl), Math.abs(fr)));
        assertEquals(fl / mx, out.drive[0], 1e-6);
        assertEquals(fr / mx, out.drive[1], 1e-6);
        in.rx = 0;
        run(DpadDrive.DPAD_STOP_S);
        for (double p : out.drive) {
            assertEquals("ramped to 0", 0, p, EPS);
        }
        in.down = true;
        step();
        in.down = false;
        step();
        in.ly = -1;                                          // the left stick takes over the ramp at once
        step();
        for (double p : out.drive) {
            assertEquals(1, p, EPS);
        }
        in.ly = 0;
        in.up = true;
        step();
        in.b = true;                                         // B = 0 at once, even with the D-pad still held
        step();
        in.b = false;
        for (double p : out.drive) {
            assertEquals(0, p, EPS);
        }
        in.up = false;                                       // no ramp after a B either
        step();
        for (double p : out.drive) {
            assertEquals(0, p, EPS);
        }
    }

    @Test
    public void startOrBWithTheDpadHeldStopsUntilAPhysicalRelease() {
        in.up = true;
        step();
        assertEquals(DpadDrive.DPAD_SPEED, out.drive[0], EPS);
        in.start = true;                                     // START chord: 0 at once
        step();
        assertEquals(0, out.drive[0], EPS);
        in.start = false;                                    // START released, D-pad still held: still 0
        run(0.1);
        assertEquals(0, out.drive[0], EPS);
        in.up = false;
        step();
        in.up = true;
        step();
        assertEquals(DpadDrive.DPAD_SPEED, out.drive[0], EPS);
        in.up = false;
        run(0.5);
        in.b = in.left = true;                               // B and a D-pad direction in the SAME loop
        step();
        assertEquals(0, out.drive[0], EPS);
        in.b = false;
        run(0.1);
        assertEquals("left still held: nothing until released", 0, out.drive[0], EPS);
    }

    @Test
    public void yOnAShooterFaultThatCannotBeReArmedSaysWhy() {
        in.shooterFault = "SHOOTER NO SPEED";
        in.shooterDiag = "x";
        in.shooterRearmNo = "no re-arms left (3 used) - fix it, restart the OpMode";
        step();
        in.y = true;
        step();
        in.y = false;
        assertTrue(m.lastButton(), m.lastButton().equals("Y -> faults cleared - shooter NOT re-armed: no re-arms left"
                + " (3 used) - fix it, restart the OpMode"));
    }

    @Test
    public void onlyYReArmsTheShooterBClearsTheRestWithoutUsingARearm() {
        in.shooterFault = "SHOOTER NO SPEED";
        in.shooterDiag = "x";
        step();
        in.b = true;
        step();
        in.b = false;
        assertTrue(out.clearFaults);
        assertFalse("B never re-arms the shooter", out.rearmShooter);
        assertTrue(m.lastButton(), m.lastButton().endsWith("faults cleared - shooter fault stays (only Y re-arms it)"));
        step();
        in.y = true;
        step();
        in.y = false;
        assertTrue(out.rearmShooter);
    }

    @Test
    public void aCarriedZeroGivesAbsoluteTurretLimits() {
        in.turretZeroed = true;
        in.turretDeg = 200;
        in.back = true;
        step();
        in.right = true;
        step();
        assertEquals(ManualLogic.TURRET_POWER, out.turretPower, EPS);
        in.turretDeg = 344;                                  // keeps moving (no watchdog trip)
        step();
        assertEquals(ManualLogic.TURRET_POWER, out.turretPower, EPS);
        in.turretDeg = 345;                                  // 350 - 5 deg margin
        step();
        assertEquals(0, out.turretPower, EPS);
        assertTrue(m.lastButton(), m.lastButton().contains("15..345 deg limit"));
        in.right = false;
        step();
        in.turretDeg = 16;
        in.left = true;
        step();
        assertEquals(-ManualLogic.TURRET_POWER, out.turretPower, EPS);
        in.turretDeg = 15;
        step();
        assertEquals(0, out.turretPower, EPS);
    }

    @Test
    public void aTurretEncoderThatDoesNotCountTripsTheJogWithinAThirdOfASecond() {
        in.back = true;
        step();
        in.right = true;
        double t0 = t;
        while (out == null || !m.turretTripped()) {
            step();
            if (t - t0 > 1) {
                break;
            }
        }
        assertTrue(m.turretTripped());
        assertTrue("trip after ~0.3 s: " + (t - t0), t - t0 <= ManualLogic.TURRET_ENC_S + 0.06);
        assertEquals(0, out.turretPower, EPS);
        assertTrue(out.warnings.toString(), out.warnings.toString().contains("TURRET ENCODER"));
        in.turretDeg = 10;                                   // a turret that turns never trips
        in.right = in.back = false;
        step();
        in.y = true;
        step();
        in.y = false;
        assertFalse(m.turretTripped());
        in.back = true;
        step();
        in.right = true;
        for (int k = 0; k < 50; k++) {
            step();
            in.turretDeg += 4;
        }
        assertFalse(m.turretTripped());
    }

    @Test
    public void bAckPressedDuringADashStopsItButNeverJogsTheTurret() {
        in.left = true;                                      // a drive dash
        step();
        assertTrue(Math.abs(out.drive[0]) > 0.5);
        in.back = true;                                      // BACK while the dash is held
        for (int k = 0; k < 5; k++) {
            step();
            assertEquals("no turret jog from a drive press", 0, out.turretPower, EPS);
            for (double p : out.drive) {
                assertEquals("the dash stops at once", 0, p, EPS);
            }
        }
        in.left = false;                                     // a NEW press with BACK held jogs
        step();
        in.left = true;
        step();
        assertEquals(-ManualLogic.TURRET_POWER, out.turretPower, EPS);
    }

    @Test
    public void aSustainedRbStoreOnAFullStackRestsBeforeTheStallGuardCouldTrip() {
        org.firstinspires.ftc.teamcode.lr1.logic.MotorGuard guard = new org.firstinspires.ftc.teamcode.lr1.logic.MotorGuard();
        guard.stallPower = LR1Config.INDEXER_STALL_POWER;
        in.idxVel = 0;                                       // a packed stack: the indexer cannot move
        in.rb = true;
        boolean rested = false;
        for (int i = 0; i < 250; i++) {                      // 5 s of RB held
            step();
            double sent = guard.update(t, out.indexer, Double.NaN, in.idxVel);
            rested |= out.indexer == 0;
            assertTrue("never a JAM", guard.state() != org.firstinspires.ftc.teamcode.lr1.logic.MotorGuard.State.JAM);
            assertTrue(sent >= 0);
        }
        assertTrue(rested);
        assertTrue(m.lastButton(), m.lastButton().contains("stack packed"));
        in.idxVel = 200;                                     // room again (a ball shot / moved): stores on
        boolean stores = false;
        for (int i = 0; i < 30; i++) {
            step();
            stores |= out.indexer == ManualLogic.PACK_POWER;
        }
        assertTrue(stores);
    }

    @Test
    public void theKickerLineShowsTheRealCommandAndReadinessUsesTheTwoSidedBand() {
        in.x = true;
        step();
        in.x = false;
        in.shooterRpm = 0.96 * ManualLogic.RPM_PRESETS[0];   // 96 %: was "at speed" with the old one-sided 95 % rule
        run(0.5);
        assertFalse(m.atSpeed());
        assertEquals(0, out.kicker, EPS);
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        run(0.5);
        assertTrue(m.atSpeed());
        assertTrue(out.kicker > 0);
        assertTrue(m.kickerOn() && m.kickerReady());
        in.shooterRpm = 1.04 * ManualLogic.RPM_PRESETS[0];   // 4 % over (the MID preset's region): not at speed
        step();
        assertFalse(m.atSpeed());
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        run(0.5);
        in.a = true;                                         // scoop swings: kicker held off though ready
        step();
        in.a = false;
        assertEquals(0, out.kicker, EPS);
        assertFalse("shows the real command", m.kickerOn());
    }

    @Test
    public void aClearedCurrentTripKeepsTheAbsoluteLimitsAnEncoderTripEndsTheJog() {
        in.turretZeroed = true;
        in.turretDeg = 330;
        in.back = true;
        step();
        in.right = true;
        for (int i = 0; i < 20; i++) {                       // > 2 A for 0.25 s while it moves: CURRENT trip
            in.t = t;
            in.idxSent = 0;
            out = m.update(in, 3.0);
            t += 0.02;
            in.turretDeg += 0.5;
        }
        assertTrue(m.turretTripped());
        assertFalse(m.turretEncoderFault());
        in.right = in.back = false;
        step();
        in.y = true;
        step();
        in.y = false;
        assertFalse(m.turretTripped());
        in.back = true;
        step();
        in.turretDeg = 346;                                  // the absolute 345 limit still holds after the clear
        in.right = true;
        step();
        assertEquals(0, out.turretPower, EPS);
        in.turretDeg = 300;
        step();
        assertEquals(ManualLogic.TURRET_POWER, out.turretPower, EPS);
        for (int i = 0; i < 25; i++) {                       // the encoder stops counting: ENCODER trip
            step();
        }
        assertTrue(m.turretEncoderFault());
        in.right = in.back = false;
        step();
        in.y = true;
        step();
        in.y = false;
        in.back = true;
        step();
        in.right = true;
        for (int i = 0; i < 5; i++) {
            step();
            in.turretDeg += 5;
            assertEquals("no jog after an encoder trip, even cleared", 0, out.turretPower, EPS);
        }
        assertTrue(m.lastButton(), m.lastButton().contains("ENCODER fault - no jog"));
    }

    @Test
    public void rbHeldThroughPlayWaitsForThePlayBlockWriteToSettle() {
        m.blockerClosedAt(t);                                // the OpMode's BLOCK write at PLAY
        in.rb = true;
        step();
        assertEquals(0, out.indexer, EPS);
        run(ManualFeed.CLOSE_S - 0.06);
        assertEquals(0, out.indexer, EPS);
        run(0.1);
        assertEquals(ManualLogic.PACK_POWER, out.indexer, EPS);
    }
}
