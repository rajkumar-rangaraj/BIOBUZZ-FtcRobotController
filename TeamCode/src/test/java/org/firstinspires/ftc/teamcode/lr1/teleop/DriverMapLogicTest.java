package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretGuard;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.junit.Test;

/** one test per button / safety rule of the 5 Dec driver map (DriverMapLogic) on the SimRobot model */
public class DriverMapLogicTest {
    private static final double EPS = 1e-9;

    @Test
    public void blockerOpensOnlyWhenAimedReadyAndInRange() {
        DriverMapHarness s = new DriverMapHarness();
        s.tap("x");
        assertTrue(s.logic.aimMode());
        assertTrue("flywheel to the table RPM", s.out.shooterRpm > 2000);
        assertFalse("not ready yet: closed", s.out.blockerRetract);
        boolean[] checked = {false};
        boolean open = s.runUntil(5, () -> {
            if (s.logic.gate() == DriverMapLogic.Gate.BACK_OFF && !checked[0]) {
                checked[0] = true;
                assertTrue("aimed", s.logic.aimed());
                assertTrue("flywheel ready", s.in.shooterReady);
                assertTrue("in turret range", s.logic.solver.turretInRange);
            }
            return s.logic.gate() == DriverMapLogic.Gate.OPEN;
        });
        assertTrue(open);
        assertTrue(checked[0]);
        assertTrue(s.out.blockerRetract);
        assertEquals(LR1Config.KICKER_FEED_POWER, s.out.kicker, EPS);
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    @Test
    public void bClosesTheBlockerAfterTheFeedStopsHomesTheTurretAndStopsTheFlywheel() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(4);
        s.sim.h += Math.toRadians(40);                       // turret away from home while aiming
        assertTrue(s.aimAndOpen(5));
        s.in.rb = true;
        s.run(0.3);
        s.set("b", true);
        s.step();
        assertFalse(s.logic.aimMode());
        assertEquals(0, s.out.shooterRpm, EPS);
        assertEquals("kicker stops at once", 0, s.out.kicker, EPS);
        assertEquals("indexer stops at once (RB still held)", 0, s.out.indexer, EPS);
        assertTrue("blocker stays open while the feed may still move", s.out.blockerRetract);
        s.set("b", false);
        assertTrue(s.runUntil(1.0, () -> !s.out.blockerRetract));
        s.in.rb = false;
        s.run(1.5);
        assertEquals(TurretMath.MARK_DEG, s.sim.turretDeg, LR1Config.TURRET_DEADBAND_DEG + 0.5);
        assertEquals(TurretMath.MARK_DEG, s.logic.turretTargetDeg(), EPS);
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    @Test
    public void rbStoresWithTheFlywheelOffAndStopsWhenPacked() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.balls.add(0.0);                                // one ball low in the stack
        s.in.rb = true;
        s.step();
        assertEquals(s.cfg.indexerLoadPower, s.out.indexer, EPS);
        assertEquals(0, s.out.shooterRpm, EPS);
        assertFalse(s.out.blockerRetract);
        s.run(3.0);                                          // ball reaches the top: stack packed
        assertTrue("indexer rests on a packed stack",
                s.runUntil(0.5, () -> s.out.indexer == 0 && s.warning("stack packed")));
        assertEquals(0, s.sim.fired);
        s.in.rb = false;
        s.in.lb = true;
        s.step();
        assertEquals("LB = reverse", -s.cfg.indexerLoadPower, s.out.indexer, EPS);
        s.in.lb = false;
        s.sim.turretDeg = 60;                                // outside the LOAD RANGE: indexer holds
        s.in.rb = true;
        s.step();
        assertEquals(0, s.out.indexer, EPS);
        assertTrue(s.warning("LOAD RANGE"));
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    @Test
    public void triggersRunTheRollers() {
        DriverMapHarness s = new DriverMapHarness();
        s.in.rt = 1;
        s.step();
        assertEquals(s.logic.rollerInPower, s.out.rollers, EPS);
        s.in.rt = 0;
        s.in.lt = 1;
        s.step();
        assertEquals(s.cfg.ejectRollerPower, s.out.rollers, EPS);
        s.in.lt = 0;
        s.step();
        assertEquals(0, s.out.rollers, EPS);
    }

    @Test
    public void dpadIsFullSpeedFieldCentricIgnoresSticksAndStopsOnRelease() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.h = Math.toRadians(90);                        // RED driver forward = +x; robot faces +y
        s.in.up = true;
        s.in.lx = 0.7;                                       // ignored while a D-pad is held
        s.in.rx = 0.5;
        s.step();
        double fwd = (s.out.drive[0] + s.out.drive[1]) / 2, left = (s.out.drive[1] - s.out.drive[0]) / 2;
        double turn = (s.out.drive[1] - s.out.drive[2]) / 2;
        assertEquals("away from the driver = robot's right", 0, fwd, 1e-6);
        assertEquals(-1, left, 1e-6);
        assertEquals("no turn", 0, turn, 1e-6);
        s.in.up = false;
        s.in.lx = s.in.rx = 0;
        s.step();
        for (double p : s.out.drive) {
            assertEquals("release = 0 power (BRAKE)", 0, p, EPS);
        }
        s.sim.healthy = false;                               // robot-centric fallback
        s.in.up = true;
        s.step();
        for (double p : s.out.drive) {
            assertEquals(1, p, EPS);
        }
        assertFalse(s.out.fieldCentric);
    }

    @Test
    public void scoopTogglesWithOnePressWhileDriving() {
        DriverMapHarness s = new DriverMapHarness();
        s.in.ly = -1;
        s.sim.vy = 30;
        s.set("a", true);
        s.step();
        assertEquals("first command: STOW (start state unknown)", ScoopControl.Cmd.STOW, s.out.scoop);
        s.set("a", false);
        s.run(LR1Config.SCOOP_MOVE_S + 0.1);
        s.set("a", true);
        s.step();
        assertEquals(ScoopControl.Cmd.DEPLOY, s.out.scoop);
    }

    @Test
    public void startHoldResetsThePoseOnlyWhenStillAndNotInAChord() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.x += 25;
        s.sim.vx = 6;                                        // moving
        s.in.start = true;
        s.run(2.0);
        assertEquals(0, s.poseResets);
        assertTrue(s.warning("pose reset waits"));
        s.in.start = false;
        s.sim.vx = 0;
        s.run(0.2);
        s.in.start = true;
        s.in.a = true;                                       // START + A = Driver Station chord
        s.run(2.0);
        assertEquals(0, s.poseResets);
        assertEquals("no scoop from the chord", ScoopControl.State.UNKNOWN, s.logic.scoop.state());
        s.in.start = s.in.a = false;
        s.run(0.2);
        s.in.start = true;
        s.run(1.4);
        assertEquals(0, s.poseResets);
        s.run(0.2);
        assertEquals(1, s.poseResets);
        assertEquals(FieldConstants.start(FieldConstants.Alliance.RED).x, s.sim.x, 1e-6);
    }

    @Test
    public void buttonsHeldAtStartAreIgnoredUntilReleased() {
        DriverMapHarness s = new DriverMapHarness(FieldConstants.Alliance.RED, false);
        s.in.x = s.in.rb = s.in.up = s.in.a = true;
        s.in.rt = 1;
        s.sim.balls.add(0.0);
        s.run(0.5);
        assertFalse(s.logic.aimMode());
        assertEquals(0, s.out.indexer, EPS);
        assertEquals(0, s.out.rollers, EPS);
        for (double p : s.out.drive) {
            assertEquals(0, p, EPS);
        }
        assertEquals(ScoopControl.State.UNKNOWN, s.logic.scoop.state());
        s.in.x = s.in.rb = s.in.up = s.in.a = false;
        s.in.rt = 0;
        s.step();
        s.in.x = s.in.rb = s.in.up = true;
        s.in.rt = 1;
        s.step();
        assertTrue(s.logic.aimMode());
        assertTrue(s.out.indexer > 0);
        assertTrue(s.out.rollers > 0);
        double max = 0;
        for (double p : s.out.drive) {
            max = Math.max(max, Math.abs(p));
        }
        assertEquals("D-pad: full speed", 1, max, 1e-6);
    }

    @Test
    public void stickButtonsAndBackToggle() {
        DriverMapHarness s = new DriverMapHarness();
        s.in.ly = -1;
        s.step();
        double full = s.out.drive[0];
        s.tap("l3");
        s.step();
        assertTrue(s.logic.slow());
        assertEquals(full * s.cfg.slowScale, s.out.drive[0], 1e-6);
        s.tap("l3");
        assertFalse(s.logic.slow());
        s.in.ly = 0;
        s.sim.h = Math.toRadians(30);
        s.tap("r3");
        assertEquals(Math.toRadians(30) - FieldConstants.driverForwardRad(FieldConstants.Alliance.RED),
                s.logic.driveOffsetRad(), 1e-9);
        s.in.ly = -1;                                        // stick forward = robot forward now
        s.step();
        assertEquals(1, s.out.drive[0], 1e-6);
        assertEquals(1, s.out.drive[1], 1e-6);
        s.in.ly = 0;
        s.tap("back");
        assertFalse(s.out.fieldCentric);
        s.tap("back");
        assertTrue(s.out.fieldCentric);
    }

    @Test
    public void yClearsFaultsWithTheExistingRules() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.turretFault = TurretGuard.Fault.CURRENT;
        s.extra = i -> i.shooterFault = s.clears == 0 ? "SHOOTER STALL" : null;
        s.in.rb = true;
        s.tap("y");
        assertEquals("refused while RB is held", 0, s.clears);
        assertTrue(s.warning("release RT / LT / RB / LB"));
        s.in.rb = false;
        s.tap("y");
        assertEquals(1, s.clears);
        assertEquals("CURRENT fault with a trusted zero: cleared", 1, s.turretClears);
        assertEquals(TurretGuard.Fault.NONE, s.sim.turretFault);
        s.sim.turretFault = TurretGuard.Fault.JUMP;
        s.tap("y");
        assertEquals("max every 2 s", 1, s.clears);
        s.run(2.0);
        s.tap("y");
        assertEquals(2, s.clears);
        assertEquals("JUMP: pit only", 1, s.turretClears);
    }

    @Test
    public void noTurretMotionBeforeTheZero() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.turretZeroed = false;
        s.tap("x");
        s.run(1.0);
        assertEquals(0, s.out.turretPower, EPS);
        assertFalse(s.out.blockerRetract);
        assertTrue(s.warning("TURRET NOT ZEROED"));
    }
}
