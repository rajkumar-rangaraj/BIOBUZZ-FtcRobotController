package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

/** review round 13: one test per bug (each failed before its fix) */
public class DriverMapRound13Test {
    private static boolean ballInside(DriverMapHarness s) {
        return !s.sim.balls.isEmpty() || s.sim.gripped || s.sim.atNip;
    }

    /** STOWED scoop, robot shot empty, blocker open again */
    private static DriverMapHarness emptyAndOpen(int lag, double tau) {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.idxLagLoops = lag;
        s.sim.idxAccelTauS = tau;
        s.tap("a");
        s.run(LR1Config.SCOOP_MOVE_S + 0.1);
        s.shootEmpty();
        assertFalse(s.logic.stackMaybeLoaded());
        assertTrue(s.aimAndOpen(6));
        return s;
    }

    /** #1: a grip on the last powered loop of an RB tap (the rollers stop right after) is still counted */
    @Test
    public void aGripOnTheTapsLastPoweredLoopCounts() {
        for (int lag : new int[]{1, 4}) {
            for (double tau : new double[]{0.1, 0.5}) {
                for (double hd : new double[]{0.10, 0.16, 0.22}) {
                    DriverMapHarness s = emptyAndOpen(lag, tau);
                    s.sim.mouth.add(s.sim.t + hd - 0.04);
                    s.in.rb = true;
                    s.run(hd);
                    s.in.rb = false;
                    s.run(0.2);
                    String at = "lag " + lag + " tau " + tau + " hold " + hd;
                    if (ballInside(s)) {
                        assertTrue(at + ": a ball is inside", s.logic.stackMaybeLoaded());
                    }
                    s.tap("b");
                    assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
                    s.tap("a");
                    if (ballInside(s)) {
                        assertEquals(at + ": no DEPLOY", ScoopControl.State.STOWED, s.logic.scoop.state());
                    }
                }
            }
        }
    }

    /** #2: a roller stall makes the MotorGuard switch them OFF (retry): that time is no roller dwell */
    @Test
    public void aRollerRetryDoesNotCountAsDwell() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.mouth.add(s.sim.t + 0.02);
        s.in.rt = 1;
        s.run(0.12);
        s.in.rt = 0;
        s.step();
        assertTrue(s.sim.gripped);
        assertTrue(s.aimAndOpen(6));
        s.sim.rollerStallUntil = s.sim.t + 0.4;              // stalled: the guard trips after 0.3 s, OFF 0.5 s
        s.in.rb = true;
        boolean[] bad = {false};
        s.runUntil(8, () -> {
            bad[0] |= ballInside(s) && !s.logic.stackMaybeLoaded();
            return false;
        });
        assertFalse("STACK EMPTY with the ball still in the grip (fired " + s.sim.fired + ")", bad[0]);
    }

    /** #3: a first pull under a steady load must not become the "free" baseline: a real grip later is still seen */
    @Test
    public void aLoadedPullIsNotLearnedAsFreeRunning() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();                                      // round 18: a confirmed level first
        assertTrue(s.aimAndOpen(6));
        // round 17 (self-referenced): a load present from a pull's very first reading cannot be told from free running;
        // a load that STARTS during the pull is a step - that pull is never learned from
        s.in.rb = true;
        s.run(0.3);
        s.sim.rollerLoad = true;                             // first pull: then a steady load
        s.run(0.6);
        s.in.rb = false;
        s.sim.rollerLoad = false;
        s.tap("b");                                          // a new opening = a new window = a new gentle pull
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        assertTrue(s.aimAndOpen(6));
        int before = s.logic.gripEdges();
        s.sim.mouth.add(s.sim.t);                            // second pull: a real grip from its first reading
        s.in.rb = true;
        s.run(0.3);
        assertTrue("grip seen (edges " + before + " -> " + s.logic.gripEdges() + ")", s.logic.gripEdges() > before);
    }

    /** #4: the rollers recover from a fault on the same loop as an A press after STACK EMPTY: no DEPLOY */
    @Test
    public void aRollerRecoveryOnTheALoopBlocksTheDeploy() {
        DriverMapHarness s = new DriverMapHarness();
        s.tap("a");
        s.run(LR1Config.SCOOP_MOVE_S + 0.1);
        s.shootEmpty();
        boolean[] fault = {true};
        s.extra = i -> i.rollerFault = fault[0] ? "ROLLER JAM: stall" : null;
        s.run(0.3);                                          // (round 14: the fault itself already means maybe loaded)
        fault[0] = false;                                    // recovery ...
        s.set("a", true);                                    // ... and A on the same loop
        s.step();
        assertNotEquals(ScoopControl.Cmd.DEPLOY, s.out.scoop);
        assertTrue(s.logic.stackMaybeLoaded());
    }

    /** #5: LB pressed while backing off: no BACK_OFF -> OPENING; the blocker opens only after LB is released */
    @Test
    public void lbDuringTheBackOffKeepsTheBlockerShut() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(2);
        s.tap("x");
        assertTrue(s.runUntil(5, () -> s.logic.gate() == DriverMapLogic.Gate.BACK_OFF));
        s.in.lb = true;
        boolean[] opened = {false};
        s.runUntil(1.0, () -> {
            opened[0] |= s.out.blockerRetract;
            return false;
        });
        assertFalse("no opening while LB is held " + s.gateLog, opened[0]);
        s.in.lb = false;
        assertTrue(s.gateLog.toString(), s.runUntil(5, () -> s.logic.gate() == DriverMapLogic.Gate.OPEN));
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }
}
