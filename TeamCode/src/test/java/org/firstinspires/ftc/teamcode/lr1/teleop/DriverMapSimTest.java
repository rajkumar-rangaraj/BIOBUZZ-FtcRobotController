package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.junit.Test;

/**
 * Simulated matches for the 5 Dec driver map (DriverMapLogic) on SimRobot - the TeleOp sim that checks the safety
 * rules every 20 ms step (no NaN command, no kick before the blocker dwell, no blocker close on a running feed, the
 * indexer only inside the LOAD RANGE, no MotorGuard JAM, turret inside the soft limits).
 */
public class DriverMapSimTest {
    private static final FieldConstants.Alliance[] BOTH = FieldConstants.Alliance.values();

    private static void noViolations(DriverMapHarness s) {
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    private static double distTo(double[] p, FieldConstants.Pose c) {
        return Math.hypot(p[0] - c.x, p[1] - c.y);
    }

    @Test
    public void storeWithTheBlockerShutThenAimAndShootBothAlliances() {
        for (FieldConstants.Alliance a : BOTH) {
            DriverMapHarness s = new DriverMapHarness(a, true);
            for (double at : new double[]{0.5, 2.0, 3.5}) {
                s.sim.mouth.add(at);
            }
            s.in.rt = 1;
            s.in.rb = true;
            boolean[] everOpen = {false};
            s.runUntil(8, () -> {
                everOpen[0] |= s.out.blockerRetract;
                return false;
            });
            assertEquals(a + ": 3 balls stored", 3, s.sim.held());
            assertFalse(a + ": blocker shut while storing", everOpen[0]);
            assertEquals(0, s.sim.fired);
            assertEquals(0, s.out.shooterRpm, 0);
            s.in.rt = 0;
            s.tap("x");                                      // RB still held: shoots once open
            assertTrue(a + ": 3 shots", s.runUntil(8, () -> s.sim.fired == 3));
            s.in.rb = false;
            s.tap("b");
            s.run(1.5);
            assertFalse(s.out.blockerRetract);
            assertEquals(0, s.out.shooterRpm, 0);
            assertEquals(TurretMath.MARK_DEG, s.sim.turretDeg, 2.0);
            FieldConstants.Pose cell = FieldConstants.cell(a, FieldConstants.Cell.AUDIENCE);
            for (double[] p : s.sim.landings) {
                assertTrue(a + ": shot lands within 2.5 in of the CELL: " + distTo(p, cell), distTo(p, cell) < 2.5);
            }
            noViolations(s);
        }
    }

    @Test
    public void xCornerCasesKeepTheBlockerShutWithAWarning() {
        // pose unhealthy: no flywheel, turret home
        DriverMapHarness s = new DriverMapHarness();
        s.preload(2);
        s.sim.healthy = false;
        s.tap("x");
        s.run(3);
        assertEquals(DriverMapLogic.Gate.CLOSED, s.logic.gate());
        assertEquals(0, s.out.shooterRpm, 0);
        assertEquals(TurretMath.MARK_DEG, s.logic.turretTargetDeg(), 0);
        assertTrue(s.warning("POSE UNHEALTHY"));
        noViolations(s);

        // turret not zeroed: no turret power at all
        s = new DriverMapHarness();
        s.preload(2);
        s.sim.turretZeroed = false;
        s.tap("x");
        s.run(3);
        assertEquals(DriverMapLogic.Gate.CLOSED, s.logic.gate());
        assertEquals(0, s.out.turretPower, 0);
        assertTrue(s.warning("TURRET NOT ZEROED"));
        assertTrue(s.warning("NO SHOOTING"));
        noViolations(s);

        // target out of turret range: the robot faces the CELL (turret would have to point forward)
        s = new DriverMapHarness();
        s.preload(2);
        FieldConstants.Pose cell = FieldConstants.cell(FieldConstants.Alliance.RED, FieldConstants.Cell.AUDIENCE);
        s.sim.h = Math.atan2(cell.y - s.sim.y, cell.x - s.sim.x);
        s.tap("x");
        s.run(3);
        assertFalse(s.logic.solver.turretInRange);
        assertEquals(DriverMapLogic.Gate.CLOSED, s.logic.gate());
        assertTrue(s.warning("OUT OF TURRET RANGE"));
        assertTrue("waits at a soft limit", Math.abs(s.logic.turretTargetDeg() - TurretMath.MIN_DEG) < 1e-9
                || Math.abs(s.logic.turretTargetDeg() - TurretMath.MAX_DEG) < 1e-9);
        assertEquals(0, s.sim.fired);
        noViolations(s);

        // flywheel never ready (e.g. a weak battery): aimed, but the blocker stays shut
        DriverMapHarness w = new DriverMapHarness();
        w.preload(2);
        w.extra = i -> i.shooterReady = false;
        w.tap("x");
        w.run(3);
        assertTrue(w.logic.aimed());
        assertEquals(DriverMapLogic.Gate.CLOSED, w.logic.gate());
        assertEquals(0, w.sim.fired);
        noViolations(w);
    }

    @Test
    public void drivingWhileAimedTracksAndTheBlockerFollowsTheAim() {
        DriverMapHarness s = new DriverMapHarness();
        assertTrue(s.aimAndOpen(5));
        s.sim.vx = 8;                                        // slide along the wall at 8 in/s
        double worst = 0;
        for (int i = 0; i < 75; i++) {
            s.step();
            if (i >= 15) {                                   // after the lead step of the start (v x tof)
                worst = Math.max(worst, Math.abs(s.sim.turretDeg - s.logic.solver.turretLegalDeg));
            }
            if (!s.logic.aimed()) {
                assertEquals("never kicks off-aim", 0, s.out.kicker, 0);
            }
        }
        assertTrue("turret tracks while driving (worst " + worst + " deg)", worst < 2.0);
        assertEquals("a short aim loss only pauses the feed " + s.gateLog, 1, s.opened);
        assertEquals(DriverMapLogic.Gate.OPEN, s.logic.gate());
        assertTrue(s.out.kicker > 0);
        s.sim.vx = 0;
        s.sim.omega = Math.toRadians(400);                   // spin faster than the turret: aim lost
        assertTrue(s.runUntil(1.0, () -> !s.logic.aimed()));
        assertEquals(0, s.out.kicker, 0);
        assertTrue("closes when the aim stays lost", s.runUntil(2.0, () -> !s.out.blockerRetract));
        s.sim.omega = 0;
        s.sim.h = FieldConstants.start(FieldConstants.Alliance.RED).headingRad;
        assertTrue("reopens when aimed again", s.runUntil(5, () -> s.logic.gate() == DriverMapLogic.Gate.OPEN));
        assertEquals(s.gateLog.toString(), 2, s.opened);
        noViolations(s);
    }

    @Test
    public void bDuringAFeedNeverClosesOnTheMovingFeed() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(4);
        assertTrue(s.aimAndOpen(5));
        s.in.rb = true;
        assertTrue(s.runUntil(3, () -> s.sim.fired >= 2 && s.out.indexer > 0));
        s.set("b", true);
        s.step();
        int fired = s.sim.fired;
        assertEquals(0, s.out.kicker, 0);
        assertEquals(0, s.out.indexer, 0);
        assertTrue(s.out.blockerRetract);
        s.set("b", false);
        s.run(2.0);                                          // RB still held: storage only after the blocker is down
        assertFalse(s.out.blockerRetract);
        assertEquals("no ball after B", fired, s.sim.fired);
        assertEquals(0, s.out.shooterRpm, 0);
        assertEquals(TurretMath.MARK_DEG, s.sim.turretDeg, 2.0);
        noViolations(s);
    }

    @Test
    public void poseTurningUnhealthyMidAimClosesSafelyAndResumes() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(4);
        assertTrue(s.aimAndOpen(5));
        s.in.rb = true;
        s.run(0.3);
        s.sim.healthy = false;
        s.step();
        assertEquals(0, s.out.kicker, 0);
        assertEquals(0, s.out.indexer, 0);
        assertEquals(0, s.out.shooterRpm, 0);
        assertTrue(s.warning("POSE UNHEALTHY"));
        assertTrue(s.runUntil(1.0, () -> !s.out.blockerRetract));
        s.run(1.0);
        assertEquals(TurretMath.MARK_DEG, s.logic.turretTargetDeg(), 0);
        assertTrue("aim mode stays on", s.logic.aimMode());
        s.sim.healthy = true;
        assertTrue(s.runUntil(5, () -> s.logic.gate() == DriverMapLogic.Gate.OPEN));
        noViolations(s);
    }

    @Test
    public void dpadFullSpeedFieldCentricAllDirectionsHeadingsAndAlliances() {
        String[] dirs = {"up", "down", "left", "right"};
        double[][] driver = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};   // driver frame {forward, left}
        for (FieldConstants.Alliance a : BOTH) {
            for (double hDeg : new double[]{0, 45, 90, 137, 180, -90}) {
                DriverMapHarness s = new DriverMapHarness(a, true);
                s.sim.h = Math.toRadians(hDeg);
                for (int d = 0; d < 4; d++) {
                    s.set(dirs[d], true);
                    s.in.lx = 0.9;                           // sticks are ignored while a D-pad is held
                    s.in.ly = -0.4;
                    s.in.rx = -0.6;
                    s.step();
                    double[] want = DriveMath.fieldToRobot(driver[d][0], driver[d][1], s.sim.h,
                            FieldConstants.driverForwardRad(a));
                    double[] p = s.out.drive;
                    double max = 0;
                    for (double v : p) {
                        max = Math.max(max, Math.abs(v));
                    }
                    String at = a + " " + dirs[d] + " at " + hDeg + " deg";
                    assertEquals(at + ": full speed", 1, max, 1e-6);
                    double fwd = (p[0] + p[1]) / 2, left = (p[1] - p[0]) / 2, ccw = (p[1] - p[2]) / 2;
                    double n = Math.hypot(fwd, left);
                    assertEquals(at, want[0], fwd / n, 1e-6);
                    assertEquals(at, want[1], left / n, 1e-6);
                    assertEquals(at + ": no turn", 0, ccw, 1e-6);
                    s.set(dirs[d], false);
                    s.in.lx = s.in.ly = s.in.rx = 0;
                    s.step();
                    for (double v : s.out.drive) {
                        assertEquals(at + ": release = brake", 0, v, 0);
                    }
                }
                noViolations(s);
            }
        }
    }

    @Test
    public void scoopWhileDrivingButNotWhileTheBlockerIsOpen() {
        DriverMapHarness s = new DriverMapHarness();
        s.in.lx = 0.8;
        s.sim.vx = 25;
        s.set("a", true);
        s.step();
        assertEquals(ScoopControl.Cmd.STOW, s.out.scoop);
        s.set("a", false);
        s.run(LR1Config.SCOOP_MOVE_S + 0.1);
        s.tap("a");
        assertEquals(ScoopControl.State.DEPLOYING, s.logic.scoop.state());
        s.in.lx = 0;
        s.sim.vx = 0;
        s.run(LR1Config.SCOOP_MOVE_S + 0.1);
        assertTrue(s.aimAndOpen(5));
        s.tap("a");
        assertEquals("refused while feeding", ScoopControl.State.DEPLOYED, s.logic.scoop.state());
        assertTrue(s.warning("not while shooting"));
        noViolations(s);
    }

    @Test
    public void startResetRefusedWhileMovingOrTurning() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.omega = Math.toRadians(45);                    // turning in place, sticks idle
        s.in.start = true;
        s.run(2.5);
        assertEquals(0, s.poseResets);
        s.in.start = false;
        s.sim.omega = 0;
        s.in.ly = -0.5;                                      // driving with the stick
        s.in.start = true;
        s.run(2.5);
        assertEquals(0, s.poseResets);
        s.in.start = false;
        s.in.ly = 0;
        s.run(0.2);
        s.in.start = true;
        s.run(1.6);
        assertEquals(1, s.poseResets);
        noViolations(s);
    }

    @Test
    public void togglesAndClearFaultsDuringAMatch() {
        DriverMapHarness s = new DriverMapHarness(FieldConstants.Alliance.BLUE, true);
        boolean[] jam = {true};
        s.extra = i -> i.indexerFault = jam[0] ? "INDEXER JAM: stall" : null;
        s.sim.balls.add(0.0);
        s.in.rb = true;
        s.step();
        assertEquals("no indexer with a latched jam", 0, s.out.indexer, 0);
        assertTrue(s.warning("INDEXER JAM"));
        s.in.rb = false;
        s.tap("y");
        assertEquals(1, s.clears);
        jam[0] = false;                                      // the OpMode reset the guard
        s.in.rb = true;
        s.step();
        assertTrue(s.out.indexer > 0);
        s.in.rb = false;
        s.tap("l3");
        s.tap("back");
        s.sim.h = Math.toRadians(200);
        s.tap("r3");
        assertTrue(s.logic.slow());
        assertTrue(s.logic.robotCentricForced());
        assertEquals(Math.toRadians(200) - Math.PI, s.logic.driveOffsetRad(), 1e-9);
        s.tap("back");
        s.in.ly = -1;                                        // field-centric from the R3 heading: robot forward
        s.step();
        for (double v : s.out.drive) {
            assertEquals(s.cfg.slowScale, v, 1e-6);
        }
        noViolations(s);
    }

    @Test
    public void buttonsHeldIntoStartDoNothingUntilReleased() {
        DriverMapHarness s = new DriverMapHarness(FieldConstants.Alliance.BLUE, false);
        s.preload(2);
        s.in.x = s.in.rb = s.in.y = s.in.start = s.in.left = true;
        s.in.rt = s.in.lt = 1;
        s.run(2.0);
        assertFalse(s.logic.aimMode());
        assertEquals(0, s.poseResets);
        assertEquals(0, s.clears);
        assertEquals(0, s.out.indexer, 0);
        assertEquals(0, s.out.rollers, 0);
        assertEquals(0, s.sim.fired);
        for (double v : s.out.drive) {
            assertEquals(0, v, 0);
        }
        noViolations(s);
    }
}
