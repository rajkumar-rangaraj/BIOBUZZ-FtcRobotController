package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.logic.BlockerSequence;
import org.junit.Test;

/**
 * Fast software sim: the TeleOp logic against SimRobot from intake to shot (no FTC SDK). Every step the sim checks
 * the safety rules (no NaN command, no kick before the blocker dwell, no blocker close on a running feed, the
 * indexer only inside the LOAD RANGE, no MotorGuard JAM from a pack check, turret inside the soft limits).
 */
public class SimMatchTest {
    private static double distTo(double[] p, FieldConstants.Pose c) {
        return Math.hypot(p[0] - c.x, p[1] - c.y);
    }

    @Test
    public void intakeFourBallsRejectTheFifthThenShootAll() {
        SimHarness s = new SimHarness();
        for (double at : new double[]{0.5, 2.5, 4.5, 6.5, 8.5}) {
            s.sim.mouth.add(at);
        }
        s.in.lt = 1.0;                                       // hold INTAKE
        boolean full = s.runUntil(40, () -> s.logic.held() == 4 && s.sim.held() == 4);
        assertTrue("4 balls counted in time (held " + s.logic.held() + ", sim " + s.sim.held() + ")", full);
        s.run(4.0);                                          // keep holding INTAKE with a 5th ball waiting
        assertEquals(4, s.logic.held());
        assertEquals(4, s.sim.held());
        assertTrue("never more than 4 controlled", s.sim.maxControlled <= 4);
        assertTrue("rollers never pull IN at 4", s.out.rollers <= 0);
        s.in.lt = 0;
        s.run(0.5);

        s.in.rt = 1.0;                                       // hold SHOOT
        boolean empty = s.runUntil(10, () -> s.sim.fired == 4);
        assertTrue("4 shots fired (fired " + s.sim.fired + ")", empty);
        s.run(1.5);
        s.in.rt = 0;
        s.run(1.0);
        assertEquals(0, s.logic.held());
        assertEquals(4, s.sim.fired);
        assertFalse("blocker back at BLOCK", s.out.blockerRetract);
        assertEquals(BlockerSequence.State.BLOCKED, s.logic.shoot.seq.state());
        assertEquals(0.0, s.out.kicker, 0);
        FieldConstants.Pose cell = FieldConstants.cell(FieldConstants.Alliance.RED, FieldConstants.Cell.AUDIENCE);
        for (double[] p : s.sim.landings) {
            assertTrue("still shot lands within 2.5 in of the CELL: " + distTo(p, cell), distTo(p, cell) < 2.5);
        }
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    private SimHarness movingShot(boolean lead) {
        TeleOpConfig cfg = new TeleOpConfig();
        cfg.leadEnabled = lead;
        cfg.prespinDefault = true;                           // spun up before the run starts
        SimHarness s = new SimHarness(cfg, FieldConstants.Alliance.RED);
        s.preload(4);
        s.sim.x -= 20;                                       // start beside the axis: cross it during the volley
        s.run(2.0);                                          // pre-spin + aim while still
        s.sim.vx = 10.0;                                     // drive sideways past the CELL at 10 in/s
        s.run(0.5);
        s.in.rt = 1.0;
        s.runUntil(8, () -> s.sim.fired == 4);
        s.in.rt = 0;
        s.run(1.0);
        return s;
    }

    @Test
    public void shootOnTheMoveLeadsTheShots() {
        FieldConstants.Pose cell = FieldConstants.cell(FieldConstants.Alliance.RED, FieldConstants.Cell.AUDIENCE);
        SimHarness lead = movingShot(true);
        assertEquals(4, lead.sim.fired);
        for (double[] p : lead.sim.landings) {
            assertTrue("lead shot within 2.5 in: " + distTo(p, cell), distTo(p, cell) < 2.5);
        }
        assertTrue(lead.sim.violations.toString(), lead.sim.violations.isEmpty());
        SimHarness none = movingShot(false);
        double worst = 0;
        for (double[] p : none.sim.landings) {
            worst = Math.max(worst, distTo(p, cell));
        }
        assertTrue("without the lead the shots drift by v x tof: " + worst, worst > 2.5);
    }

    @Test
    public void tooFastNeverFeeds() {
        SimHarness s = new SimHarness();
        s.preload(4);
        s.run(2.0);
        s.sim.vx = s.cfg.maxShotSpeedInPerS + 6;
        s.in.rt = 1.0;
        s.run(0.5);
        assertTrue(s.logic.shotProblem(), s.logic.shotProblem().startsWith("TOO FAST"));
        s.run(2.5);
        assertEquals(0, s.sim.fired);
        s.sim.vx = 0;                                        // stop (back on the spot): the held trigger now shoots
        s.sim.x = FieldConstants.start(FieldConstants.Alliance.RED).x;
        s.runUntil(6, () -> s.sim.fired == 4);
        assertEquals(4, s.sim.fired);
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }
}
