package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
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
        in.turretZeroed = true;                              // review 13 Dec: no jog without a zero on the mark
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
    public void aFaultEndsTheShotAndClearingItNeverResumesIt() {
        atSpeed();
        holdRb();
        run(0.3);
        assertEquals(ManualFeed.State.FEED, m.feed.state());
        in.shooterFault = "SHOOTER FAULT: test";
        step();
        assertFalse(m.volley());
        assertEquals("feed 0 at once", 0, out.indexer + out.kicker, EPS);
        run(ManualFeed.HOLD_CLOSE_MAX_S + 0.02);
        assertFalse("LOCKED once still / within 0.15 s", out.blockerRetract);
        in.y = true;                                         // Y clears it (the OpMode resets the guard)
        step();
        in.y = false;
        in.shooterFault = null;
        for (int i = 0; i < 150; i++) {                      // RB still held
            step();
            assertFalse("no resume without a fresh RB press", m.volley());
            assertEquals(0, out.indexer, EPS);
            assertFalse(out.blockerRetract);
        }
        assertEquals(ManualFeed.State.IDLE, m.feed.state());
        holdRb();
        assertTrue(m.volley());
        assertTrue(out.blockerRetract);
        in.rb = false;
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

    /** RB released (if held), then pressed and left HELD (11 Dec: hold-to-shoot) */
    private void holdRb() {
        in.rb = false;
        step();
        in.rb = true;
        step();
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
    public void rbHeldWithTheFlywheelOnOpensAtOnceFeedsAtSpeedAndADeadShooterIsNamed() {
        in.x = true;
        step();
        in.x = false;
        assertEquals(ManualLogic.RPM_PRESETS[0], out.shooterRpm, EPS);
        in.rb = true;
        step();
        assertTrue("11 Dec: the gate unlocks at once", out.blockerRetract);
        run(2.5);                                            // the flywheel does not turn (not connected)
        assertEquals("no feed below speed", 0, out.indexer, EPS);
        assertEquals(0, out.kicker, EPS);
        assertTrue(out.blockerRetract);
        assertTrue(m.lastButton(), m.lastButton().contains("shooter not connected?"));
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        run(0.3);                                            // the speed settles (0.15 s): feed 0.9 + kicker
        assertEquals(ManualFeed.State.FEED, m.feed.state());
        assertTrue(out.kicker > 0 && out.blockerRetract);
        assertEquals(0.9, out.indexer, EPS);
        assertTrue(m.lastButton(), m.lastButton().startsWith("RB -> SHOOTING: gate open, feeding"));
        in.rb = false;
        step();
        assertEquals("release: feed 0 at once", 0, out.kicker + out.indexer, EPS);
        assertTrue("the gate waits for a new still reading", out.blockerRetract);
        assertTrue(m.lastButton(), m.lastButton().startsWith("RB -> gate locking"));
        for (int i = 0; i < 4; i++) {                        // still readings, but the kicker coasts (review round 2)
            step();
            assertTrue("kicker coast " + i, out.blockerRetract);
        }
        step();                                              // 0.10 s after the kicker's first zero (release loop)
        assertFalse("still (idxVel 0) + the kicker coasted: LOCKED", out.blockerRetract);
        assertTrue(m.lastButton(), m.lastButton().startsWith("RB -> gate LOCKED: RB released"));
        in.b = true;                                         // B: flywheel off + clear faults
        step();
        assertEquals(0, out.shooterRpm, EPS);
        assertTrue(out.clearFaults);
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
        assertTrue(m.lastButton(), m.lastButton().startsWith("RB -> indexer IN (store) - X = flywheel ON, then HOLD RB"));
    }

    @Test
    public void theKickerStaysOffWhileLockedAndRunsOnlyWhileTheFeedShoots() {
        in.x = true;
        step();
        in.x = false;
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        for (int i = 0; i < 50; i++) {                       // 11 Dec: at speed, gate LOCKED = kicker OFF
            step();
            assertFalse(out.blockerRetract);
            assertEquals("never while the gate is locked", 0, out.kicker, EPS);
        }
        assertTrue("ready, but held", m.kickerReady());
        assertFalse(m.kickerOn());
        holdRb();
        assertTrue("UNLOCK at once", out.blockerRetract);
        assertEquals("review round 1: no feed onto the still-closing lock", 0, out.kicker + out.indexer, EPS);
        double unlock = t - 0.02;
        while (out.kicker == 0 && t < unlock + 0.5) {
            step();
        }
        assertEquals("feed + kicker OPEN_DELAY_S after the unlock", ManualFeed.OPEN_DELAY_S, t - 0.02 - unlock, 1e-6);
        assertTrue(out.blockerRetract && out.kicker > 0 && out.indexer > 0);
        in.rb = false;
        step();
        assertEquals("release: kicker off at once", 0, out.kicker, EPS);
        run(0.2);
        assertFalse(out.blockerRetract);
        run(1.0);
        assertEquals(0, out.kicker, EPS);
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
        tapRb();                                             // a fresh press with the flywheel on = SHOOT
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

    @Test
    public void reviewOnlyTheFailedHubsSamplesAreInvalid() {
        atSpeed();
        holdRb();
        run(0.3);
        assertEquals(ManualFeed.State.FEED, m.feed.state());
        in.rb = false;                                       // released while the shooter's hub read fails: still LOCKs
        for (int i = 0; i < 10; i++) {
            in.shooterReadFailed();
            step();
        }
        assertFalse(out.blockerRetract);
        in.idxValid = true;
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
    public void reviewRbPressedUnderLbThenLbReleasedNeverStoresIntoTheLockedGate() {
        atSpeed();
        in.lb = true;
        step();
        in.rb = true;                                        // RB pressed while LB is held: no shot starts
        step();
        assertFalse(m.volley());
        in.lb = false;                                       // LB released, RB still held
        for (int i = 0; i < 50; i++) {
            step();
            assertFalse(out.blockerRetract);
            assertEquals("no 0.4 store into the locked gate at speed", 0, out.indexer, EPS);
        }
        assertTrue(m.lastButton(), m.lastButton().contains("no store with the flywheel ON"));
        in.rb = false;
        step();
        in.rb = true;                                        // a fresh press: shoots - the gate opens with the feed
        for (int i = 0; i < 20; i++) {
            step();
            assertTrue(m.volley());
            assertTrue("the gate is open whenever the indexer feeds", out.indexer <= 0 || out.blockerRetract);
        }
        assertTrue(out.blockerRetract && out.indexer > 0);
        in.rb = false;
    }

    @Test
    public void reviewLbPausesTheShotsKickerToo() {
        atSpeed();
        holdRb();
        run(0.3);
        assertEquals(ManualFeed.State.FEED, m.feed.state());
        assertTrue(out.kicker > 0 && out.indexer > 0);
        in.lb = true;
        for (int i = 0; i < 20; i++) {
            step();
            assertEquals("indexer paused", 0, out.indexer, EPS);
            assertEquals("kicker paused: no launch", 0, out.kicker, EPS);
            assertTrue("the gate stays open", out.blockerRetract);
        }
        assertTrue(m.lastButton(), m.lastButton().contains("paused by LB"));
        in.lb = false;
        run(0.3);
        assertTrue("resumes at speed", out.kicker > 0 && out.indexer > 0);
        in.rb = false;
    }

    @Test
    public void theReleaseStopsTheFeedAtOnceAndLocksOnceStillOrAfter015s() {
        atSpeed();
        holdRb();
        run(0.3);
        assertEquals(ManualFeed.State.FEED, m.feed.state());
        in.idxVel = 300;                                     // the stack still coasting
        in.rb = false;
        double rel = t;
        step();
        assertEquals(0, out.indexer + out.kicker, EPS);
        while (out.blockerRetract && t < rel + 1) {
            step();
            assertEquals(0, out.indexer + out.kicker, EPS);
        }
        assertEquals("moving: LOCK at HOLD_CLOSE_MAX_S", ManualFeed.HOLD_CLOSE_MAX_S, t - 0.02 - rel, 0.021);
        assertFalse(m.feed.closeCapped());
        // again, the stack still after 0.06 s: LOCK on that reading
        in.idxVel = 0;
        run(0.4);
        holdRb();
        run(0.3);
        in.idxVel = 300;
        in.rb = false;
        rel = t;
        step();
        step();
        step();
        assertTrue(out.blockerRetract);
        in.idxVel = 20;                                      // one encoder count: still (< 45)
        step();
        assertTrue("the kicker's 0.10 s coast is not over yet", out.blockerRetract);
        step();
        assertTrue("review round 3: the coast counts from the release loop's zero write", out.blockerRetract);
        step();
        assertFalse(out.blockerRetract);
        assertEquals(0.10, t - 0.02 - rel, 1e-6);
        in.idxVel = 0;
    }

    /** 11 Dec: RB store on a packed stack whose encoder reads -20 / 0 / +20 (45 t/s still test): packs and rests */
    @Test
    public void aStoreOnAPackedStackWithAPlusMinus20EncoderRests() {
        double[] noise = {-20, 0, 20};
        in.rb = true;
        boolean rested = false;
        int i = 0;
        for (; i < 15 && !rested; i++) {                     // within 0.3 s (MotorGuard's stall time)
            in.idxVel = noise[i % 3];
            step();
            rested = i > 0 && out.indexer == 0 && m.packed();
        }
        assertTrue("packed after " + i + " loops", rested);
        in.rb = false;
        in.idxVel = 0;
    }

    @Test
    public void theFeedStartsAfterAFullStretchAtSpeedThenRunsThroughDipsAndPausesBelow85Percent() {
        in.x = true;
        step();
        in.x = false;
        double target = ManualLogic.RPM_PRESETS[0];
        in.shooterRpm = target;
        in.rb = true;
        step();
        assertTrue(out.blockerRetract);
        assertEquals("never before the speed has settled", 0, out.kicker, EPS);
        run(0.3);
        assertTrue(out.kicker > 0 && out.indexer > 0);
        in.shooterRpm = 0.93 * target;                       // a ball's dip: non-stop through it (above 85 %)
        for (int i = 0; i < 5; i++) {
            step();
            assertTrue("non-stop through a dip", out.kicker > 0 && out.indexer > 0);
        }
        in.shooterRpm = 0.8 * target;                        // a sag below 85 %: pause, the gate stays open
        step();
        assertEquals(0, out.indexer, EPS);
        assertEquals(0, out.kicker, EPS);
        assertTrue(out.blockerRetract);
        in.shooterRpm = 0.88 * target;                       // still below the 90 % resume
        run(0.1);
        assertEquals(0, out.indexer, EPS);
        in.shooterRpm = 0.91 * target;
        step();
        assertTrue("resumes at 90 %", out.kicker > 0 && out.indexer > 0);
        in.rb = false;
    }

    @Test
    public void aShootPressNeverStoresEvenAfterBEndedIt() {
        in.x = true;
        step();
        in.x = false;
        in.shooterRpm = 0.5 * ManualLogic.RPM_PRESETS[0];    // never at speed: the gate is open, nothing feeds
        in.rb = true;                                        // a SHOOT press, held
        step();
        assertTrue(m.volley());
        run(1.0);
        assertEquals("waiting: no store, no feed", 0, out.indexer, EPS);
        in.b = true;                                         // flywheel off: the shot ends, RB still held
        step();
        in.b = false;
        assertFalse(m.volley());
        in.shooterRpm = 0;
        run(1.0);
        assertFalse(out.blockerRetract);
        assertEquals("the SHOOT press, still held: no store", 0, out.indexer, EPS);
        in.rb = false;
        step();
        in.rb = true;                                        // a fresh press with the flywheel off = store
        step();
        assertEquals(ManualLogic.PACK_POWER, out.indexer, EPS);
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
        in.turretDeg = org.firstinspires.ftc.teamcode.lr1.logic.TurretMath.MAX_DEG - ManualLogic.TURRET_LIMIT_MARGIN_DEG;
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

    /** review 13 Dec: with no zero on the FRONT mark the turret never jogs (no window around an unknown INIT angle) */
    @Test
    public void withNoZeroTheTurretNeverJogsAndSaysHowToZero() {
        in.turretZeroed = false;
        in.turretDeg = 0;                                    // from INIT: anywhere on the robot
        in.back = true;
        step();
        for (boolean right : new boolean[]{true, false}) {
            in.right = right;
            in.left = !right;
            step();
            assertEquals(0, out.turretPower, EPS);
            assertTrue(m.lastButton(), m.lastButton().contains("NOT ZEROED") && m.lastButton().contains("FRONT mark"));
            in.right = in.left = false;
            step();
        }
        assertTrue(ManualLogic.turretInitLine(false, false).contains("FRONT mark (shooter over the intake)"));
        assertTrue(ManualLogic.turretInitLine(false, false).contains("HOLD X"));
        assertFalse(ManualLogic.turretInitLine(true, true).contains("NOT"));
    }

    /** review 13 Dec: a trusted zero is never reset in INIT; a bumped one is shown NOT valid */
    @Test
    public void aTrustedZeroIsNeverResetInInitAndABumpIsShown() {
        String far = ManualLogic.zeroDecision(true, 80);
        assertTrue(far, far.contains("turret not on the mark: 80 deg"));
        assertTrue(ManualLogic.zeroDecision(true, -11).contains("-11 deg"));
        String near = ManualLogic.zeroDecision(true, 9.5);
        assertTrue(near, near.contains("zero already good") && near.contains("9.5"));   // kept: no +94.5 deg jog
        assertTrue(ManualLogic.zeroDecision(true, -9.5).contains("zero already good"));
        assertNull("no trusted zero: reset (the crew aligned it)", ManualLogic.zeroDecision(false, Double.NaN));
        String bumped = ManualLogic.turretInitLine(true, false);
        assertTrue(bumped, bumped.contains("zero NOT valid") && bumped.contains("hold X on the mark"));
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
        in.rb = false;                                       // 11 Dec: release = LOCK at once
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
        in.rb = false;                                       // release = LOCK
        for (int i = 0; i < 40 && out.blockerRetract; i++) {
            step();
        }
        assertFalse("close commanded", out.blockerRetract);
        double closeT = t - 0.02;
        in.rb = true;                                        // re-pressed 20 ms after the close: a new shot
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
        in.rb = false;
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
        in.turretDeg = 20;                                   // 13 Dec: HOME = FRONT, soft limits -90..+90
        in.back = true;
        step();
        in.right = true;
        step();
        assertEquals(ManualLogic.TURRET_POWER, out.turretPower, EPS);
        in.turretDeg = 84;                                   // keeps moving (no watchdog trip)
        step();
        assertEquals(ManualLogic.TURRET_POWER, out.turretPower, EPS);
        in.turretDeg = 85;                                   // 90 - 5 deg margin
        step();
        assertEquals(0, out.turretPower, EPS);
        assertTrue(m.lastButton(), m.lastButton().contains("-85..85 deg limit"));
        in.right = false;
        step();
        in.turretDeg = -84;
        in.left = true;
        step();
        assertEquals(-ManualLogic.TURRET_POWER, out.turretPower, EPS);
        in.turretDeg = -85;                                  // across 0 to the other limit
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
        in.rb = true;
        run(0.3);
        assertTrue("shooting: the gate is open", out.blockerRetract);
        assertEquals("not at speed: no kicker", 0, out.kicker, EPS);
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        run(0.5);
        assertTrue(m.atSpeed());
        assertTrue(out.kicker > 0);
        assertTrue(m.kickerOn() && m.kickerReady());
        in.shooterRpm = 1.04 * ManualLogic.RPM_PRESETS[0];   // 4 % over (the MID preset's region): not at speed
        step();
        assertFalse(m.atSpeed());
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];
        in.rb = false;                                       // released: LOCKED, kicker off though ready
        run(0.5);
        assertEquals(0, out.kicker, EPS);
        assertFalse("shows the real command", m.kickerOn());
        assertTrue(m.kickerReady());
    }

    @Test
    public void aClearedCurrentTripKeepsTheAbsoluteLimitsAnEncoderTripEndsTheJog() {
        in.turretZeroed = true;
        in.turretDeg = 60;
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
        in.turretDeg = 86;                                   // the absolute 85 limit still holds after the clear
        in.right = true;
        step();
        assertEquals(0, out.turretPower, EPS);
        in.turretDeg = 30;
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
