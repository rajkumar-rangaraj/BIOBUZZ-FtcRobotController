package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.ReadyGate;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretGuard;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.junit.Test;

/** one test per button / safety rule of the driver map (DriverMapLogic) on the SimRobot model */
public class DriverMapLogicTest {
    private static final double EPS = 1e-9;

    /** runs s for seconds; true if the blocker was ever commanded open */
    private static boolean everOpened(DriverMapHarness s, double seconds) {
        boolean[] open = {false};
        s.runUntil(seconds, () -> {
            open[0] |= s.out.blockerRetract || s.logic.gate() != DriverMapLogic.Gate.CLOSED;
            return false;
        });
        return open[0];
    }

    @Test
    public void blockerOpensOnlyWhenEveryGatePasses() {
        DriverMapHarness s = new DriverMapHarness();
        s.tap("x");
        assertTrue(s.logic.aimMode());
        assertTrue("flywheel to the table RPM", s.out.shooterRpm > 2000);
        assertFalse("not ready yet: closed", s.out.blockerRetract);
        boolean[] checked = {false};
        boolean open = s.runUntil(5, () -> {
            if (s.logic.gate() == DriverMapLogic.Gate.BACK_OFF && !checked[0]) {
                checked[0] = true;
                ShotSolver v = s.logic.solver;
                assertTrue(s.logic.aimed());
                assertTrue(s.in.shooterReady);
                assertTrue("this loop's RPM in band", ReadyGate.shooterInBand(s.in.shooterRpm, s.out.shooterRpm));
                assertTrue(v.turretInRange && s.cfg.inLoadRange(s.in.turretDeg));
                assertTrue(v.speedOk && v.yawOk && v.offAxisOk && v.distanceIn >= 36);
            }
            return s.logic.gate() == DriverMapLogic.Gate.OPEN;
        });
        assertTrue(open);
        assertTrue(checked[0]);
        assertEquals(LR1Config.KICKER_FEED_POWER, s.out.kicker, EPS);
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    @Test
    public void eachShotGateKeepsTheBlockerShutWithItsWarning() {
        FieldConstants.Pose cell = FieldConstants.cell(FieldConstants.Alliance.RED, FieldConstants.Cell.AUDIENCE);
        // {x, y, heading deg, vx, omega deg/s}, warning
        Object[][] cases = {
                // 13 Dec: the robot faces the CELL (turret HOME = FRONT); the last case: the SHIPPED load range
                {new double[]{cell.x, 12, 90, 24, 0}, "TOO FAST"},
                {new double[]{cell.x, 12, 90, 0, 90}, "TURNING"},
                {new double[]{cell.x + 40, 40, 159.4, 0, 0}, "off the CELL axis"},
                {new double[]{cell.x, 30, 90, 0, 0}, "TOO CLOSE"},
                {new double[]{cell.x, 12, 30, 0, 0}, "outside 90..270"},
        };
        for (Object[] c : cases) {
            double[] p = (double[]) c[0];
            DriverMapHarness s = new DriverMapHarness();
            if (((String) c[1]).startsWith("outside")) {
                s.shippedLoadRange();                         // turret 60 deg: inside -90..+90, outside 90..270
            }
            s.sim.x = p[0];
            s.sim.y = p[1];
            s.sim.h = Math.toRadians(p[2]);
            s.sim.vx = p[3];
            s.sim.omega = Math.toRadians(p[4]);
            s.tap("x");
            boolean[] warned = {false};
            boolean opened = false;
            for (int i = 0; i < 60; i++) {
                s.step();
                warned[0] |= s.warning((String) c[1]);
                opened |= s.out.blockerRetract;
            }
            assertTrue(c[1] + " warning " + s.out.warnings, warned[0]);
            assertFalse(c[1] + ": blocker shut", opened);
            assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
        }
    }

    @Test
    public void staleReadinessNeverOpens() {
        DriverMapHarness s = new DriverMapHarness();
        // the ready flag is from last loop: THIS loop's reading 5 % low must keep the blocker shut
        s.extra = i -> i.shooterRpm = i.shooterTargetRpm * 0.95;
        s.tap("x");
        assertFalse(everOpened(s, 3));
        // readiness lost during the back-off: back to BLOCKED, not RETRACT (the next try opens without a second
        // back-off: DriverMapRound2Test.backOffIsNotRepeated)
        DriverMapHarness r = new DriverMapHarness();
        r.extra = i -> {
            if (r.logic.gate() == DriverMapLogic.Gate.BACK_OFF) {
                i.shooterReady = false;
            }
        };
        r.tap("x");
        assertTrue(r.runUntil(3, () -> r.gateLog.size() >= 2));
        assertTrue(r.gateLog.toString(), r.gateLog.get(0).endsWith("BACK_OFF") && r.gateLog.get(1).endsWith("CLOSED"));
    }

    private static boolean everOpenedRetract(DriverMapHarness s, double seconds) {
        boolean[] open = {false};
        s.runUntil(seconds, () -> {
            open[0] |= s.out.blockerRetract;
            return false;
        });
        return open[0];
    }

    @Test
    public void bClosesOnlyAfterTheFeedIsStillHomesTheTurretAndStopsTheFlywheel() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(4);
        s.sim.h += Math.toRadians(40);                       // turret away from home while aiming
        assertTrue(s.aimAndOpen(5));
        s.in.rb = true;
        s.run(0.3);
        s.set("b", true);
        s.step();
        assertFalse(s.logic.aimMode());
        assertTrue("flywheel kept until BLOCKED (a coasting ball gets a real shot)", s.out.shooterRpm > 2000);
        assertEquals("kicker stops at once", 0, s.out.kicker, EPS);
        assertEquals("indexer stops at once (RB still held)", 0, s.out.indexer, EPS);
        assertTrue("blocker stays open while the feed may still move", s.out.blockerRetract);
        s.set("b", false);
        s.in.rb = false;
        s.in.lb = true;                                      // LB is held off too while closing
        assertTrue(s.runUntil(1.5, () -> {
            assertEquals(0, s.out.indexer, EPS);
            return !s.out.blockerRetract;
        }));
        s.step();
        assertEquals("settle after BLOCK: no indexer", 0, s.out.indexer, EPS);
        assertEquals("flywheel off once BLOCKED", 0, s.out.shooterRpm, EPS);
        s.run(0.4);
        assertEquals("then LB works", -s.cfg.indexerLoadPower, s.out.indexer, EPS);
        s.in.lb = false;
        s.run(1.5);
        assertEquals(TurretMath.MARK_DEG, s.sim.turretDeg, LR1Config.TURRET_DEADBAND_DEG + 0.5);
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
        s.shippedLoadRange();
        s.sim.turretDeg = 60;                                // outside the SHIPPED LOAD RANGE: indexer holds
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
    public void dpadDrivesAt85PercentTheRightStickTurnsAndAReleaseRampsDown() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.h = Math.toRadians(90);                        // RED driver forward = +x; robot faces +y
        s.in.up = true;
        s.in.lx = 0.7;                                       // the left stick is ignored while a D-pad is held
        s.step();
        double[] want = {0.85, -0.85, -0.85, 0.85};          // away from the driver = the robot's right: strafe right
        for (int i = 0; i < 4; i++) {
            assertEquals(want[i], s.out.drive[i], 1e-6);
        }
        s.in.lx = 0;
        s.in.rx = 1;                                         // 8 Dec: the right stick X still turns
        s.step();
        double c = -s.cfg.turnScale;                         // stick right = clockwise
        double[] raw = {0.85 - c, -0.85 + c, -0.85 - c, 0.85 + c};
        double max = Math.max(1, Math.max(Math.abs(raw[0]), Math.abs(raw[1])));
        for (int i = 0; i < 4; i++) {
            assertEquals("translation + turn, fastest wheel <= 1", raw[i] / max, s.out.drive[i], 1e-3);
        }
        s.in.rx = 0;
        s.step();
        s.in.up = false;                                     // release: ramp to 0 over DPAD_STOP_S
        s.step();
        double prev = Math.abs(s.out.drive[0]);
        assertEquals(0.85, prev, 0.03);
        int n = 0;
        while (Math.abs(s.out.drive[0]) > 0 && n++ < 50) {
            s.step();
            assertTrue("falls", Math.abs(s.out.drive[0]) < prev + 1e-9);
            prev = Math.abs(s.out.drive[0]);
        }
        assertEquals("0 after DpadDrive.DPAD_STOP_S", DpadDrive.DPAD_STOP_S, n * s.sim.dt, 2.5 * s.sim.dt);
        s.in.ly = -1;
        s.step();
        assertTrue("the sticks drive at once", Math.abs(s.out.drive[0]) > 0.5);
        s.in.ly = 0;
        s.sim.healthy = false;                               // robot-centric fallback
        s.in.up = true;
        s.step();
        for (double p : s.out.drive) {
            assertEquals(0.85, p, EPS);
        }
        assertFalse(s.out.fieldCentric);
        s.set("b", true);                                    // B = the D-pad part 0 at once, also still held
        s.step();
        for (double p : s.out.drive) {
            assertEquals(0, p, EPS);
        }
        s.set("b", false);
        s.step();
        for (double p : s.out.drive) {
            assertEquals("a held D-pad drives again only after a release", 0, p, EPS);
        }
        s.in.up = false;
        s.step();
        s.in.up = true;
        s.step();
        assertEquals(0.85, s.out.drive[0], EPS);
        s.in.up = false;
        s.step();
        s.in.lx = -1;                                        // the left stick takes over the ramp at once
        s.step();
        assertArrayEquals(DriveMath.drive(-1, 0, 0, false, 0, 0, false, s.cfg), s.out.drive, 1e-9);
    }

    @Test
    public void scoopTogglesWithOnePressWhileDrivingAndStopsTheFeedWhileSwinging() {
        DriverMapHarness s = new DriverMapHarness();
        assertEquals("the robot starts with the scoop IN", ScoopControl.State.STOWED, s.logic.scoop.state());
        assertTrue("unknown at the start = maybe loaded", s.logic.stackMaybeLoaded());
        s.in.rt = 1;
        s.step();
        s.tap("a");
        assertEquals("refused while RT is held", ScoopControl.State.STOWED, s.logic.scoop.state());
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("release RB / LB / RT"));
        s.in.rt = 0;
        s.step();
        s.in.ly = -1;                                        // driving
        s.sim.vy = 30;
        s.set("a", true);
        s.step();
        assertEquals("first press = OUT, also while driving and with balls maybe inside", ScoopControl.Cmd.DEPLOY,
                s.out.scoop);
        assertTrue(s.logic.lastButton(), s.logic.lastButton().startsWith("A -> scoop OUT")
                && s.logic.lastButton().contains("balls may be inside"));
        s.set("a", false);
        s.in.lb = true;
        s.in.lt = 1;
        s.step();
        assertTrue(s.logic.scoop.moving());
        assertEquals("indexer off while the scoop swings", 0, s.out.indexer, EPS);
        assertEquals("rollers off while the scoop swings", 0, s.out.rollers, EPS);
        assertTrue("driving goes on", Math.abs(s.out.drive[0]) > 0.5);
        s.in.lb = false;
        s.in.lt = 0;
        s.run(LR1Config.SCOOP_PWM_OFF_S);
        assertEquals(ScoopControl.State.DEPLOYED, s.logic.scoop.state());
        s.tap("a");
        assertEquals(ScoopControl.State.STOWING, s.logic.scoop.state());
        assertTrue(s.logic.lastButton(), s.logic.lastButton().startsWith("A -> scoop IN"));
    }

    @Test
    public void bHoldResetsThePoseOnlyWhenStillAndNotInAChord() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.x += 25;
        s.sim.vx = 6;                                        // moving
        s.in.b = true;
        s.run(2.0);
        assertEquals(0, s.poseResets);
        assertTrue(s.warning("pose reset waits"));
        s.in.b = false;
        s.sim.vx = 0;
        s.run(0.2);
        for (String other : new String[]{"start", "rb"}) {   // START + B = the Driver Station chord; B + RB: no reset
            s.set("b", true);
            s.set(other, true);
            s.run(2.0);
            assertEquals(other, 0, s.poseResets);
            s.set("b", false);
            s.set(other, false);
            s.run(0.2);
        }
        s.in.start = true;                                   // START + A = the other Driver Station chord
        s.set("a", true);
        s.run(0.5);
        s.in.start = false;
        s.set("a", false);
        s.run(0.2);
        assertEquals("no scoop from the chord", ScoopControl.State.STOWED, s.logic.scoop.state());
        assertEquals("no CELL switch from the chord", FieldConstants.Cell.AUDIENCE, s.logic.cell());
        s.in.b = true;
        s.run(1.4);
        assertEquals(0, s.poseResets);
        s.run(0.2);
        assertEquals(1, s.poseResets);
        assertEquals(FieldConstants.start(FieldConstants.Alliance.RED).x, s.sim.x, 1e-6);
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("POSE RESET"));
    }

    @Test
    public void bHoldResetRefusedWhileTurningWithThePoseNotSet() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.healthy = false;                               // pose never set: the heading still turns
        s.sim.omega = Math.toRadians(30);
        s.in.b = true;
        s.run(3.0);
        assertEquals(0, s.poseResets);
        s.in.b = false;
        s.sim.omega = 0;
        s.run(0.2);
        s.in.b = true;
        s.run(1.6);
        assertEquals(1, s.poseResets);
    }

    @Test
    public void bTapTurnsAimOffSendsTheTurretHomeAndClearsFaults() {
        DriverMapHarness s = new DriverMapHarness();
        s.tap("x");
        s.run(1.0);
        assertTrue(s.out.shooterRpm > 0);
        s.tap("b");
        assertFalse(s.logic.aimMode());
        assertEquals(1, s.clears);
        s.run(1.0);
        assertEquals("flywheel off", 0, s.out.shooterRpm, EPS);
        assertEquals("turret home", TurretMath.MARK_DEG, s.logic.turretTargetDeg(), EPS);
        assertTrue(s.logic.lastButton(), s.logic.lastButton().startsWith("B -> AIM OFF, flywheel off, turret home,"
                + " faults cleared"));
    }

    @Test
    public void bNeverClearsATurretCurrentFaultAndALongBHasNoTapAction() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.turretDeg = 150;
        s.step();
        s.sim.turretFault = TurretGuard.Fault.CURRENT;     // latched, zero still trusted
        int left = s.logic.turretClear.remaining();
        s.in.b = true;                                       // HOLD B 1.5 s, robot still: pose reset only
        s.run(1.6);
        assertEquals(1, s.poseResets);
        s.in.b = false;
        s.run(0.2);
        assertEquals("a long B clears nothing", 0, s.clears);
        assertEquals(0, s.turretClears);
        assertEquals(left, s.logic.turretClear.remaining());
        s.run(2.0);
        s.tap("b");                                          // a SHORT B: faults, but never the turret's
        assertEquals(1, s.clears);
        assertEquals(0, s.turretClears);
        assertEquals(left, s.logic.turretClear.remaining());
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("turret fault: tap Y"));
        s.run(2.0);
        s.tap("y");                                          // only a deliberate Y re-powers the turret
        assertEquals(1, s.turretClears);
    }

    @Test
    public void theTurretHoldsWhileBIsHeldAndGoesHomeOnlyOnAShortRelease() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.turretDeg = 150;
        s.in.b = true;
        s.run(0.2);
        assertEquals("unclassified B: the turret holds", 150, s.logic.turretTargetDeg(), 1.0);
        s.run(1.5);                                          // long: consumed
        s.in.b = false;
        s.run(0.2);
        assertEquals("after a long B it still holds", 150, s.logic.turretTargetDeg(), 1.0);
        assertEquals(0, s.clears);
        s.tap("b");
        assertEquals(TurretMath.MARK_DEG, s.logic.turretTargetDeg(), EPS);
    }

    @Test
    public void aCurrentFaultKeepsTheKnownAngleSoTheLoadRangeStillHoldsTheStack() {
        DriverMapHarness s = new DriverMapHarness().shippedLoadRange();
        s.extra = i -> i.turretDeg = 40;
        s.sim.turretFault = TurretGuard.Fault.CURRENT;     // stopped, but the zero is trusted: angle KNOWN
        s.in.rb = true;
        s.run(0.2);
        assertEquals(0, s.out.indexer, EPS);
        s.in.rb = false;
        s.step();
        s.sim.turretFault = TurretGuard.Fault.ENCODER;     // the zero is void: angle unknown - storing goes on
        s.sim.turretZeroTrusted = false;
        s.in.rb = true;
        s.run(0.2);
        assertTrue(s.out.indexer > 0);
    }

    @Test
    public void turretHarnessUnpluggedRbStillStoresAndEveryPressSaysWhy() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.turretZeroed = false;                          // turret angle unknown
        s.extra = i -> {
            i.hasShooter = false;
            i.hasKicker = false;
        };
        s.in.rb = true;
        s.run(0.1);
        assertTrue("RB stores with no turret zero / shooter / kicker", s.out.indexer > 0);
        assertTrue(s.logic.lastButton(), s.logic.lastButton().startsWith("RB -> indexer IN (store)"));
        s.in.rb = false;
        s.step();
        s.tap("x");
        String x = s.logic.lastButton();
        assertTrue(x, x.startsWith("X -> AIM ON - can't aim:") && x.contains("turret not zeroed")
                && x.contains("shooter not configured") && x.contains("kicker not configured"));
        s.in.rb = true;
        s.run(0.1);
        assertTrue(s.out.indexer > 0);
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("can't shoot: turret not zeroed"));
        s.in.rb = false;
        s.step();
        s.tap("b");
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("turret stays (turret not zeroed)"));
        s.tap("y");
        assertTrue(s.logic.lastButton(), s.logic.lastButton().startsWith("Y -> faults cleared"));
        s.tap("back");
        assertTrue(s.logic.lastButton(), s.logic.lastButton().startsWith("BACK -> now ROBOT-centric"));
        s.tap("back");
        assertTrue(s.logic.lastButton(), s.logic.lastButton().startsWith("BACK -> now FIELD-centric: stick up = away"));
        s.tap("r3");
        assertTrue(s.logic.lastButton(), s.logic.lastButton().startsWith("R3 -> forward reset"));
    }

    @Test
    public void aTurretKnownOutsideTheLoadRangeStillHoldsTheStack() {
        DriverMapHarness s = new DriverMapHarness().shippedLoadRange();
        s.extra = i -> i.turretDeg = 40;                     // zeroed, KNOWN outside the shipped 90..270
        s.in.rb = true;
        s.run(0.2);
        assertEquals(0, s.out.indexer, EPS);
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("turret outside 90..270"));
    }

    @Test
    public void buttonsHeldAtStartAreIgnoredUntilReleased() {
        DriverMapHarness s = new DriverMapHarness(FieldConstants.Alliance.RED, false);
        s.in.x = s.in.rb = s.in.up = s.in.a = s.in.y = true;
        s.in.rt = 1;
        s.sim.balls.add(0.0);
        s.run(1.5);
        assertFalse(s.logic.aimMode());
        assertEquals(0, s.out.indexer, EPS);
        assertEquals(0, s.out.rollers, EPS);
        for (double p : s.out.drive) {
            assertEquals(0, p, EPS);
        }
        assertEquals(ScoopControl.State.STOWED, s.logic.scoop.state());
        assertEquals(FieldConstants.Cell.AUDIENCE, s.logic.cell());
        s.in.x = s.in.rb = s.in.up = s.in.a = s.in.y = false;
        s.in.rt = 0;
        s.step();
        assertEquals("releasing a Y held from the start clears nothing", 0, s.clears);
        s.in.rb = s.in.up = true;                            // RB pressed with aim off: a STORE press
        s.in.rt = 1;
        s.step();
        assertTrue(s.out.indexer > 0);
        s.in.x = true;
        s.step();
        assertTrue(s.logic.aimMode());
        assertTrue(s.out.rollers > 0);
        double max = 0;
        for (double p : s.out.drive) {
            max = Math.max(max, Math.abs(p));
        }
        assertEquals("D-pad: 85 %", DpadDrive.DPAD_SPEED, max, 1e-6);
    }

    @Test
    public void stickButtonsAndBackToggle() {
        DriverMapHarness s = new DriverMapHarness();
        s.in.ly = -1;
        s.step();
        double full = s.out.drive[0];
        s.set("l3", true);                                   // HOLD L3 = slow (6 Dec: as MANUAL)
        s.step();
        assertTrue(s.logic.slow());
        assertEquals(full * s.cfg.slowScale, s.out.drive[0], 1e-6);
        s.set("l3", false);
        s.step();
        assertFalse(s.logic.slow());
        assertEquals(full, s.out.drive[0], 1e-6);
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
    public void yTapClearsFaultsWithTheExistingRules() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.turretFault = TurretGuard.Fault.CURRENT;
        s.in.rb = true;
        s.step();
        s.tap("y");
        assertEquals("refused while RB is held", 0, s.clears);
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("release RT / LT / RB / LB"));
        s.in.rb = false;
        s.tap("y");
        assertEquals(1, s.clears);
        assertEquals("CURRENT fault with a trusted zero: cleared", 1, s.turretClears);
        assertEquals(TurretGuard.Fault.NONE, s.sim.turretFault);
        s.sim.turretFault = TurretGuard.Fault.JUMP;
        boolean[] jam = {true};
        s.extra = i -> i.indexerFault = jam[0] ? "INDEXER JAM: stall" : i.indexerFault;
        s.tap("y");
        assertEquals("max every 2 s (a real clearable fault)", 1, s.clears);
        s.run(2.0);
        s.tap("y");
        assertEquals(2, s.clears);
        assertEquals("JUMP: pit only", 1, s.turretClears);
    }

    @Test
    public void startTapSwitchesTheCellButAHoldOrAChordDoesNot() {
        DriverMapHarness s = new DriverMapHarness();
        s.set("y", true);
        s.run(1.5);
        s.set("y", false);
        s.step();
        assertEquals("Y has no CELL job any more", FieldConstants.Cell.AUDIENCE, s.logic.cell());
        s.set("start", true);
        s.run(0.3);
        assertEquals("on the release", FieldConstants.Cell.AUDIENCE, s.logic.cell());
        s.set("start", false);
        s.step();
        assertEquals(FieldConstants.Cell.REAR, s.logic.cell());
        assertTrue(s.out.rumbleMs > 0);
        assertTrue(s.warning("TARGET: REAR"));
        assertTrue(s.logic.describe(s.in).get(1).contains("TARGET: REAR"));
        assertTrue(s.logic.lastButton(), s.logic.lastButton().startsWith("START -> target now REAR CELL"));
        s.set("start", true);                                // held too long (accidental): nothing
        s.run(1.5);
        s.set("start", false);
        s.step();
        assertEquals(FieldConstants.Cell.REAR, s.logic.cell());
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("held too long"));
        s.set("start", true);                                // START + A: a Driver Station chord
        s.set("a", true);
        s.step();
        s.set("a", false);
        s.set("start", false);
        s.step();
        assertEquals(FieldConstants.Cell.REAR, s.logic.cell());
        s.tap("x");
        s.run(0.1);
        assertEquals(FieldConstants.cell(FieldConstants.Alliance.RED, FieldConstants.Cell.REAR).x,
                s.sim.cellTarget.x, EPS);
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

    @Test
    public void aBallAtTheKickerThatNeverLeavesIsABlockerFault() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.balls.add(0.0);
        s.in.rb = true;                                      // store: the stack stalls at the kicker
        assertTrue(s.runUntil(4, () -> s.warning("stack packed")));
        s.in.rb = false;
        s.step();
        s.sim.blockerStuck = true;                           // the pin does not move: no ball can leave
        s.tap("x");
        s.in.rb = true;                                      // RB brings the backed-off ball back to the kicker
        assertTrue(s.logic.gateFault(), s.runUntil(8, () -> s.logic.gate() == DriverMapLogic.Gate.FAULT));
        assertTrue(s.logic.gateFault().startsWith("BLOCKER?"));
        assertFalse(s.out.blockerRetract);
        assertTrue(s.warning("BLOCKER?"));
        s.sim.blockerStuck = false;
        s.in.rb = false;
        s.tap("b");
        s.tap("y");
        assertEquals(DriverMapLogic.Gate.CLOSED, s.logic.gate());
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    @Test
    public void anEmptyStackClosesTheBlockerUntilRbOrXAgain() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.balls.clear();
        assertTrue(s.aimAndOpen(5));
        s.in.rb = true;                                      // (cold: the rollers' learning pull first, round 19)
        assertTrue(s.runUntil(5, () -> s.warning("STACK EMPTY")));
        assertTrue(s.runUntil(1.5, () -> !s.out.blockerRetract));
        assertFalse("no reopen while latched", everOpenedRetract(s, 2.0));
        s.in.rb = false;
        s.step();
        s.in.rb = true;                                      // a new RB press: try again
        assertTrue(s.runUntil(5, () -> s.logic.gate() == DriverMapLogic.Gate.OPEN));
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    @Test
    public void aBReleasedJustPastTheTapLimitIsNoTapEvenBetweenSamples() {
        DriverMapLogic m = new DriverMapLogic(FieldConstants.Alliance.RED, new TeleOpConfig(),
                org.firstinspires.ftc.teamcode.lr1.logic.ShotTable.lr1());
        m.update(sample(0, false));
        m.update(sample(0.02, true));                        // B down
        assertFalse(m.update(sample(0.41, true)).clearFaults);   // still down at 390 ms
        TeleOpLogic.Outputs o = m.update(sample(0.43, false));   // up at 410 ms: past the 400 ms limit
        assertFalse("no tap action", o.clearFaults);
        assertFalse(m.lastButton(), m.lastButton().contains("faults cleared"));
        m.update(sample(3.0, true));
        o = m.update(sample(3.2, false));                    // a real tap still works
        assertTrue(o.clearFaults);
    }

    private static TeleOpLogic.Inputs sample(double t, boolean b) {
        TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
        in.t = t;
        in.b = b;
        return in;
    }

    @Test
    public void aLongBWithoutAPoseResetSaysWhatReallyHappened() {
        DriverMapLogic m = new DriverMapLogic(FieldConstants.Alliance.RED, new TeleOpConfig(),
                org.firstinspires.ftc.teamcode.lr1.logic.ShotTable.lr1());
        m.update(sample(0, false));
        for (double t = 0.02; t < 0.62; t += 0.02) {
            m.update(sample(t, true));
        }
        TeleOpLogic.Outputs o = m.update(sample(0.64, false));
        assertFalse(o.clearFaults);
        assertFalse(o.resetPoseToStart);
        assertTrue(m.lastButton(), m.lastButton().contains("too long for a tap - turret held, pose not reset"));
    }


    @Test
    public void aShooterFaultShowsItsDiagnosisAndYReArmsTheFlywheelInAimMode() {
        DriverMapHarness s = new DriverMapHarness();
        boolean[] fault = {false};
        s.extra = i -> {
            i.shooterFault = fault[0] ? "SHOOTER NO SPEED: ... -> current normal" : null;
            i.shooterDiag = fault[0] ? org.firstinspires.ftc.teamcode.lr1.logic.ShooterGuard.Diagnosis.ENCODER_CABLE.label
                    : null;
        };
        s.tap("x");
        assertTrue(s.out.shooterRpm > 2000);
        fault[0] = true;
        s.run(0.5);
        assertEquals(0, s.out.shooterRpm, EPS);
        assertTrue(s.logic.lastButton(), s.logic.lastButton().startsWith("SHOOTER FAULT -> shooter FAULT: current "
                + "normal but 0 RPM = ENCODER CABLE (E-SHO)"));
        s.set("y", true);
        s.step();
        s.set("y", false);
        assertTrue(s.out.clearFaults);
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("shooter re-armed: spins up again"));
        fault[0] = false;                                    // the OpMode reset the guard
        s.step();
        assertTrue("aim mode kept: the flywheel spins up again", s.out.shooterRpm > 2000);
    }

    @Test
    public void startOrBWithTheDpadHeldStopsUntilAPhysicalRelease() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.healthy = false;                               // robot-centric: up = all wheels forward
        s.in.up = true;
        s.step();
        assertEquals(DpadDrive.DPAD_SPEED, s.out.drive[0], EPS);
        s.set("start", true);
        s.step();
        assertEquals(0, s.out.drive[0], EPS);
        s.set("start", false);                               // START released, D-pad still held
        s.run(0.1);
        assertEquals(0, s.out.drive[0], EPS);
        s.in.up = false;
        s.step();
        s.in.up = true;
        s.step();
        assertEquals(DpadDrive.DPAD_SPEED, s.out.drive[0], EPS);
        s.in.up = false;
        s.run(0.5);
        s.set("b", true);                                    // B and a D-pad direction in the SAME loop
        s.in.left = true;
        s.step();
        assertEquals(0, s.out.drive[0], EPS);
        s.set("b", false);
        s.run(0.1);
        assertEquals("left still held: nothing until released", 0, s.out.drive[0], EPS);
    }

    @Test
    public void onlyYReArmsTheShooterBClearsTheRestWithoutUsingARearm() {
        DriverMapHarness s = new DriverMapHarness();
        s.extra = i -> {
            i.shooterFault = "SHOOTER NO SPEED";
            i.shooterDiag = "x";
        };
        s.step();
        boolean[] rearm = {false};
        s.beforeSim = o -> rearm[0] |= o.rearmShooter;
        s.tap("b");                                          // B tap = clear faults, but never a shooter re-arm
        assertEquals(1, s.clears);
        assertFalse(rearm[0]);
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("shooter fault stays (only Y re-arms it)"));
        s.run(2.1);                                          // clearFaultsEveryS
        s.tap("y");
        assertTrue(rearm[0]);
    }

    @Test
    public void theShooterReArmIsTimedByTheGuardAloneNotByTheClearThrottle() {
        DriverMapHarness s = new DriverMapHarness();
        String[] no = {"NO SPEED - wait 1 s, then Y"};
        s.extra = i -> {
            i.shooterFault = "SHOOTER NO SPEED";
            i.shooterDiag = "x";
            i.shooterRearmNo = no[0];
        };
        boolean[] rearm = {false};
        s.beforeSim = o -> rearm[0] |= o.rearmShooter;
        s.step();
        s.tap("y");                                          // refused by the guard (countdown shown)
        assertFalse(rearm[0]);
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("shooter NOT re-armed: NO SPEED - wait 1 s"));
        s.run(1.0);
        no[0] = null;                                        // the guard is ready: Y < 2 s after the last Y works
        s.tap("y");
        assertTrue("not blocked by the 2 s throttle", rearm[0]);
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("shooter re-armed"));
        rearm[0] = false;
        s.run(2.1);
        s.tap("b");                                          // a recent B clear does not block Y's re-arm either
        s.run(0.2);
        s.tap("y");
        assertTrue(rearm[0]);
    }

    @Test
    public void aYThatOnlyHadARefusedShooterReArmDoesNotThrottleTheNextClear() {
        DriverMapHarness s = new DriverMapHarness();
        String[] no = {"NO SPEED - wait 1 s, then Y"};
        s.extra = i -> {
            i.shooterFault = "SHOOTER NO SPEED";
            i.shooterDiag = "x";
            i.shooterRearmNo = no[0];
        };
        boolean[] rearm = {false};
        s.beforeSim = o -> rearm[0] |= o.rearmShooter;
        s.step();
        s.tap("y");                                          // "4.9 s": refused, nothing else to clear
        assertFalse(rearm[0]);
        s.sim.turretFault = TurretGuard.Fault.CURRENT;       // a turret fault latches
        s.run(0.96);
        no[0] = null;                                        // "5.9 s": the guard allows the re-arm
        s.tap("y");
        assertTrue(s.logic.lastButton(), rearm[0]);
        assertEquals("the turret fault is cleared too", 1, s.turretClears);
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("shooter re-armed")
                && s.logic.lastButton().contains("TURRET CURRENT cleared"));
    }

    @Test
    public void aBThatCannotClearTheTurretFaultDoesNotThrottleTheYThatCan() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.turretFault = TurretGuard.Fault.CURRENT;
        s.step();
        s.tap("b");                                          // B: "turret fault: tap Y"
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("turret fault: tap Y"));
        assertEquals(0, s.turretClears);
        s.run(0.2);
        s.tap("y");                                          // < 2 s later: not throttled
        assertEquals(s.logic.lastButton(), 1, s.turretClears);
    }

    @Test
    public void aRollerJamClosesAnIdleOpenBlockerThenYClearsIt() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(2);
        assertTrue(s.aimAndOpen(5));                         // idle OPEN: no volley
        boolean[] jam = {true};
        s.extra = i -> i.rollerFault = jam[0] ? "ROLLER JAM: stall" : null;
        s.step();
        assertEquals("the kicker stops at once", 0, s.out.kicker, EPS);
        assertEquals(0, s.out.indexer, EPS);
        assertTrue(s.runUntil(2, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        s.run(0.5);
        s.tap("y");
        assertTrue(s.logic.lastButton(), s.logic.lastButton().startsWith("Y -> faults cleared"));
        assertTrue(s.clears >= 1);
        noViolationsOf(s);
    }

    @Test
    public void bHoldsTheTurretUntilTheBlockerIsShutThenHome() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(4);
        s.sim.h += Math.toRadians(40);                       // turret away from home while aiming
        assertTrue(s.aimAndOpen(5));
        s.in.rb = true;
        s.run(0.3);
        s.in.rb = false;
        s.tap("b");                                          // tap released while the blocker is still out
        assertTrue(s.logic.gate() != DriverMapLogic.Gate.CLOSED);
        assertEquals("feed stopped at once", 0, s.out.indexer, EPS);
        assertEquals(0, s.out.kicker, EPS);
        double held = s.logic.turretTargetDeg();
        assertTrue("held, not home: " + held, Math.abs(held - TurretMath.MARK_DEG) > 5);
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("turret home once the blocker is shut"));
        assertTrue(s.runUntil(2, () -> {
            if (s.logic.gate() != DriverMapLogic.Gate.CLOSED) {
                assertEquals("still held while the blocker is out", held, s.logic.turretTargetDeg(), 1e-9);
            }
            return s.logic.gate() == DriverMapLogic.Gate.CLOSED;
        }));
        s.step();
        assertEquals("then HOME", TurretMath.MARK_DEG, s.logic.turretTargetDeg(), 1e-9);
    }

    @Test
    public void noFaultMeansNoRefusalText() {
        DriverMapHarness s = new DriverMapHarness();
        assertTrue(s.aimAndOpen(5));                         // blocker open, nothing faulted
        s.tap("y");
        assertEquals("Y -> no faults", s.logic.lastButton());
    }

    private static void noViolationsOf(DriverMapHarness s) {
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    @Test
    public void rbHeldThroughPlayWaitsForThePlayBlockWriteToSettle() {
        DriverMapHarness s = new DriverMapHarness();
        s.logic.blockerClosedAt(s.sim.t);
        s.in.rb = false;
        s.step();
        s.logic.blockerClosedAt(s.sim.t);
        s.in.rb = true;
        s.step();
        assertEquals(0, s.out.indexer, EPS);
        assertTrue(s.runUntil(0.5, () -> s.out.indexer > 0));
    }

    @Test
    public void anRbPressDuringABriefPoseLossShootsOnceThePoseIsBackWithoutARelease() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(2);
        s.tap("x");
        s.run(0.5);
        s.sim.healthy = false;                               // pose briefly unhealthy: RPM 0
        s.run(0.2);
        s.in.rb = true;                                      // RB pressed now, held
        s.run(0.3);
        assertFalse(s.logic.volley());
        s.sim.healthy = true;
        assertTrue("the held press shoots after recovery", s.runUntil(1.0, () -> s.logic.volley()));
        s.in.rb = false;
        s.tap("b");
        DriverMapHarness f = new DriverMapHarness();         // a FAULT cancels the pending request
        f.tap("x");
        f.run(0.5);
        f.sim.healthy = false;
        f.run(0.2);
        f.in.rb = true;
        f.run(0.2);
        f.extra = i -> i.indexerFault = "INDEXER JAM: stall";
        f.run(0.2);
        f.extra = i -> { };
        f.sim.healthy = true;
        f.run(1.0);
        assertFalse("cancelled by the fault", f.logic.volley());
    }

    @Test
    public void aPendingRbPressKeepsTheDeadlineOfThePress() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(4);
        s.tap("x");
        s.run(0.5);
        s.sim.healthy = false;
        s.run(0.2);
        s.in.rb = true;                                      // pressed (and held) during the pose loss
        double pressT = s.sim.t;
        s.run(2.5);                                          // a LATE recovery, 2.5 s after the press
        s.sim.healthy = true;
        s.extra = i -> i.shooterReady = false;               // the gates never pass: it waits until its deadline
        assertTrue(s.runUntil(1.0, () -> s.logic.volley()));
        assertTrue(s.runUntil(10, () -> !s.logic.volley()));
        double endT = s.sim.t;
        assertTrue(s.logic.volleyEnd(), s.logic.volleyEnd().startsWith("max time"));
        assertTrue("ends no later than 8 s after the PRESS: " + (endT - pressT),
                endT - pressT <= s.logic.volleyMaxS + 0.1);
        s.run(0.1);
        assertEquals("the feed stopped", 0, s.out.indexer, EPS);
    }

    /** closes the gate (B = aim off) with the indexer speed replaced by {@code vel} from the CLOSING loop on */
    private static double closeWith(DriverMapHarness s, java.util.function.IntToDoubleFunction vel) {
        s.sim.balls.clear();
        assertTrue(s.aimAndOpen(6));
        s.run(0.5);
        boolean[] on = {false};
        int[] n = {0};
        s.extra = i -> {
            if (on[0]) {
                i.idxVel = vel.applyAsDouble(n[0]++);
            }
        };
        on[0] = true;
        s.set("b", true);
        assertTrue(s.runUntil(1, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSING));
        double t0 = s.in.t;
        s.set("b", false);
        assertTrue(s.gateLog.toString(), s.runUntil(3, () -> s.logic.gate() != DriverMapLogic.Gate.CLOSING));
        assertEquals(DriverMapLogic.Gate.CLOSED, s.logic.gate());
        return s.in.t - t0;
    }

    /** 11 Dec: a parked indexer reads -20 / 0 / +20 (one count) - that is STILL (45 t/s): the gate locks on time */
    @Test
    public void aParkedEncoderReadingPlusMinus20IsStillAndTheGateLocks() {
        DriverMapHarness s = new DriverMapHarness();
        double[] noise = {-20, 0, 20};
        double waited = closeWith(s, k -> noise[k % 3]);
        assertTrue("locked after " + waited + " s", waited <= s.logic.closeStillS + 0.1);
    }

    /** review round 2: no speed readings at all while closing - the 1 s timeout close shows the FORCED fault too */
    @Test
    public void closingWithNoSpeedReadingsIsAForcedCloseWithItsFault() {
        DriverMapHarness s = new DriverMapHarness();
        double waited = closeWith(s, k -> Double.NaN);
        assertTrue("locked after " + waited + " s", waited >= s.logic.closeMaxWaitS - 1e-9
                && waited <= s.logic.closeMaxWaitS + 0.05);
        assertTrue("review round 2: a timeout close is a FORCED close",
                s.warning("GATE FORCED CLOSED (1.0 s cap) with NO indexer speed reading"));
        assertTrue(s.logic.logTail()[6].toString().contains("GATE FORCED CLOSED"));
    }

    /** a close on proven stillness is a normal close - no fault */
    @Test
    public void aStillCloseIsNoForcedClose() {
        DriverMapHarness s = new DriverMapHarness();
        closeWith(s, k -> 0);
        s.run(0.1);
        assertFalse(s.warning("GATE FORCED CLOSED"));
    }

    /** 11 Dec: an indexer read as moving for good no longer holds CLOSING open: the cap LOCKs it after 1 s */
    @Test
    public void closingIsCappedAtOneSecondEvenIfTheIndexerReadsMoving() {
        DriverMapHarness s = new DriverMapHarness();
        double waited = closeWith(s, k -> 300);
        assertEquals(LR1Config.GATE_CLOSING_CAP_S, s.logic.closeCapS, EPS);
        assertTrue("locked after " + waited + " s", waited >= s.logic.closeCapS - 1e-9);
        assertTrue("locked after " + waited + " s", waited <= s.logic.closeCapS + 0.05);
        assertTrue("the reason is shown", s.warning("GATE FORCED CLOSED (1.0 s cap) while the indexer read 300 t/s"));
        s.run(3.0);
        assertTrue("review round 1: still shown (and logged) until the gate opens again",
                s.warning("GATE FORCED CLOSED") && s.logic.logTail()[6].toString().contains("GATE FORCED CLOSED"));
        s.extra = i -> { };
        assertTrue(s.aimAndOpen(6));
        assertFalse("cleared by the next opening", s.warning("GATE FORCED CLOSED"));
    }

    /** 11 Dec: RB storing into the LOCKED gate on a packed stack whose encoder reads -20 / 0 / +20: it packs and rests */
    @Test
    public void aStoreOnAPackedStackWithAPlusMinus20EncoderRests() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(4);
        double[] noise = {-20, 0, 20};
        int[] n = {0};
        s.extra = i -> i.idxVel = noise[n[0]++ % 3];
        s.in.rb = true;
        assertTrue(s.runUntil(0.1, () -> s.out.indexer > 0));
        assertTrue("packed within 0.3 s (MotorGuard's stall time)",
                s.runUntil(0.3, () -> s.out.indexer == 0 && s.warning("stack packed")));
        assertEquals(DriverMapLogic.Gate.CLOSED, s.logic.gate());
        s.in.rb = false;
    }
}
