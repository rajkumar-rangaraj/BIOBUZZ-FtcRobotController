package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** review round 2: one test per bug (each failed before its fix) */
public class DriverMapRound2Test {
    private static final double EPS = 1e-9;

    /** #2: B while a ball is still on the COASTING kicker (hard indexer brake): BLOCK >= 0.3 s after that ball */
    @Test
    public void bWithABallOnTheCoastingKickerWaitsForItsDip() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.idxCoastTauS = 0.005;                          // the encoder stops at once; only the kicker coasts
        s.preload(4);
        assertTrue(s.aimAndOpen(5));
        s.in.rb = true;
        assertTrue(s.runUntil(3, () -> s.sim.fired >= 1 && s.sim.kickOnTopS >= 0.06 - EPS));
        int fired = s.sim.fired;
        s.set("b", true);
        s.step();
        s.set("b", false);
        s.in.rb = false;
        s.run(2.0);
        assertEquals("the ball on the kicker left while it coasted", fired + 1, s.sim.fired);
        assertFalse(s.out.blockerRetract);
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    /** #3: after a close the blocker does not start a new back-off before the 0.3 s settle */
    @Test
    public void noBackOffDuringThePostCloseSettle() {
        DriverMapHarness s = new DriverMapHarness();
        boolean[] notReady = {false};
        s.extra = i -> {
            if (notReady[0]) {
                i.shooterReady = false;
            }
        };
        assertTrue(s.aimAndOpen(5));
        notReady[0] = true;                                  // pause > 1 s: the blocker closes
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        double closedAt = s.sim.t;
        notReady[0] = false;
        assertTrue(s.runUntil(3, () -> s.logic.gate() != DriverMapLogic.Gate.CLOSED));
        assertTrue("next opening " + (s.sim.t - closedAt) + " s after the BLOCK", s.sim.t - closedAt >= 0.30 - EPS);
    }

    /** #6: a back-off whose readiness recheck fails is not repeated (the stack would walk down) */
    @Test
    public void backOffIsNotRepeated() {
        DriverMapHarness s = new DriverMapHarness();
        s.extra = i -> {
            if (s.logic.gate() == DriverMapLogic.Gate.BACK_OFF) {
                i.shooterReady = false;                      // every recheck at the end of the back-off fails
            }
        };
        s.tap("x");
        s.run(4);
        long backOffs = s.gateLog.stream().filter(l -> l.endsWith("BACK_OFF")).count();
        assertEquals(s.gateLog.toString(), 1, backOffs);
        assertEquals("then it opens without a second back-off", DriverMapLogic.Gate.OPEN, s.logic.gate());
    }

    /** #6: the gates must pass continuously (~0.15 s) before a back-off starts */
    @Test
    public void flickeringGatesNeverStartABackOff() {
        DriverMapHarness s = new DriverMapHarness();
        int[] n = {0};
        s.extra = i -> i.shooterReady = (n[0]++ % 4) != 0;  // ready 3 loops in 4
        s.tap("x");
        s.run(3);
        assertTrue(s.gateLog.toString(), s.gateLog.isEmpty());
    }

    /** #7: X on a packed stack WITHOUT RB: the backed-off ball is out of the kicker's reach - no false BLOCKER? */
    @Test
    public void noFalseBlockerFaultWhileTheBackedOffBallWaitsForRb() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.balls.add(0.0);
        s.in.rb = true;
        assertTrue(s.runUntil(4, () -> s.warning("stack packed")));
        s.in.rb = false;
        s.step();
        s.tap("x");
        s.run(4);
        assertTrue(s.logic.gateFault(), s.logic.gateFault().isEmpty());
        assertEquals(DriverMapLogic.Gate.OPEN, s.logic.gate());
        s.in.rb = true;                                      // RB brings it back to the kicker: it leaves
        assertTrue(s.runUntil(3, () -> s.sim.fired == 1));
        assertTrue(s.logic.gateFault(), s.logic.gateFault().isEmpty());
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    /** #4: the swing ends and an A press come in the same loop: the press is judged on THIS loop's state (STOW) */
    @Test
    public void aPressOnTheLoopTheSwingEndsIsJudgedOnThatLoop() {
        DriverMapHarness s = new DriverMapHarness();
        s.set("a", true);
        s.step();
        assertEquals("first press = OUT (the robot starts with the scoop IN)", ScoopControl.Cmd.DEPLOY, s.out.scoop);
        double deployT = s.in.t;
        s.set("a", false);
        while (s.sim.t < deployT + org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.SCOOP_MOVE_S - EPS) {
            s.step();
        }
        assertEquals(ScoopControl.State.DEPLOYING, s.logic.scoop.state());
        s.set("a", true);                                    // this loop the swing ends
        s.step();
        assertEquals(ScoopControl.Cmd.STOW, s.out.scoop);
        assertEquals(ScoopControl.State.STOWING, s.logic.scoop.state());
    }

    /** #4: the feed is off on the loop the scoop command goes out (not only from the next loop) */
    @Test
    public void feedOffOnTheScoopCommandLoop() {
        DriverMapHarness s = new DriverMapHarness();
        s.tap("a");                                          // OUT
        s.run(0.7);
        s.in.rt = 1;
        s.in.lb = true;
        s.step();
        assertTrue(s.out.rollers > 0);
        s.set("a", true);                                    // IN: allowed with the feed buttons held
        s.step();
        assertEquals(ScoopControl.Cmd.STOW, s.out.scoop);
        assertEquals("rollers off on the command loop", 0, s.out.rollers, EPS);
        assertEquals("indexer off on the command loop", 0, s.out.indexer, EPS);
    }

    /** #5 (6 Dec): "balls may be inside" only warns; OUT is still refused with RB / LB / RT held */
    @Test
    public void ballsMaybeInsideOnlyWarnsButAFeedButtonRefusesTheDeploy() {
        DriverMapHarness s = new DriverMapHarness();
        assertTrue(s.logic.stackMaybeLoaded());
        s.in.rb = true;
        s.tap("a");
        assertEquals("refused with RB held", ScoopControl.State.STOWED, s.logic.scoop.state());
        assertTrue(s.warning("release RB / LB / RT first"));
        s.in.rb = false;
        s.step();
        s.tap("a");
        assertEquals(ScoopControl.State.DEPLOYING, s.logic.scoop.state());
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("balls may be inside"));
        assertTrue("still maybe loaded", s.logic.stackMaybeLoaded());
    }

    private static TeleOpLogic.Inputs idle(double t) {
        TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
        in.t = t;
        return in;
    }

    /** 6 Dec: START is a TAP (released within 1 s; longer = nothing); Y clears faults once, on the press */
    @Test
    public void startTapLimitAndTheYPressAreOneActionEach() {
        DriverMapLogic m = new DriverMapLogic(FieldConstants.Alliance.RED, new TeleOpConfig(),
                org.firstinspires.ftc.teamcode.lr1.logic.ShotTable.lr1());
        m.update(idle(0));
        TeleOpLogic.Inputs in = idle(0.02);
        in.start = true;
        m.update(in);
        in = idle(1.0);
        in.start = true;
        m.update(in);
        m.update(idle(1.03));                                // released after 1.01 s: too long, nothing
        assertEquals(FieldConstants.Cell.AUDIENCE, m.cell());
        in = idle(1.1);
        in.start = true;
        m.update(in);
        m.update(idle(1.3));
        assertEquals(FieldConstants.Cell.REAR, m.cell());
        in = idle(4.0);
        in.y = true;
        assertTrue(m.update(in).clearFaults);
        in = idle(4.02);
        in.y = true;
        assertFalse(m.update(in).clearFaults);
        assertFalse(m.update(idle(4.04)).clearFaults);
        assertEquals(FieldConstants.Cell.REAR, m.cell());
    }

    /** #8: Y pressed inside a START chord, START released, Y still held: nothing (needs a fresh Y press) */
    @Test
    public void yHeldOutOfAStartChordDoesNothing() {
        DriverMapHarness s = new DriverMapHarness();
        s.in.start = true;
        s.step();
        s.set("y", true);
        s.run(0.5);
        s.in.start = false;
        s.run(2.0);
        assertEquals(FieldConstants.Cell.AUDIENCE, s.logic.cell());
        s.set("y", false);
        s.step();
        assertEquals(0, s.clears);
        s.tap("y");                                          // a fresh tap works
        assertEquals(1, s.clears);
    }
}
