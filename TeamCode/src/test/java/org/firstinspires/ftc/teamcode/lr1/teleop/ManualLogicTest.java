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

    private void step() {
        in.t = t;
        out = m.update(in, Double.NaN);
        t += 0.02;
    }

    private void run(double s) {
        for (int i = 0; i < Math.round(s / 0.02); i++) {
            step();
        }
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
        assertEquals("stores meanwhile", ManualLogic.PACK_POWER, out.indexer, EPS);
        assertEquals(ManualFeed.State.IDLE, m.feed.state());
        assertTrue(m.lastButton(), m.lastButton().contains("shooter not connected?"));
        in.shooterRpm = ManualLogic.RPM_PRESETS[0];          // at speed: SHOOT
        run(0.1);
        assertTrue(out.indexer < 0 || out.blockerRetract);   // back-off, then the blocker opens
        run(0.6);
        assertEquals(ManualFeed.State.FEED, m.feed.state());
        assertTrue(out.kicker > 0 && out.indexer > 0 && out.blockerRetract);
        assertTrue(m.lastButton(), m.lastButton().startsWith("RB -> SHOOT: feeding"));
        in.rb = false;
        in.b = true;                                         // B: flywheel off + clear faults
        step();
        assertEquals(0, out.shooterRpm, EPS);
        assertTrue(out.clearFaults);
        assertEquals(0, out.kicker, EPS);
    }

    @Test
    public void dpadDrivesFullSpeedBackPlusDpadTurnsTheTurretR3CyclesThePreset() {
        in.up = true;
        step();
        for (double p : out.drive) {
            assertEquals(1, Math.abs(p), 1e-6);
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
        assertEquals(1, Math.abs(out.drive[0]), 1e-6);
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
        in.rb = false;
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
        in.rb = false;
        for (int i = 0; i < 40 && out.blockerRetract; i++) {
            step();
        }
        assertFalse("close commanded", out.blockerRetract);
        double closeT = t - 0.02;
        in.rb = true;                                        // re-pressed 20 ms after the close command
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

}
