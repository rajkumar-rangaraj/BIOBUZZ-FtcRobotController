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
}
