package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.junit.Test;

/**
 * review round 19: the confirmed roller level is a grip reference while settled and at the stop reading; the gentle
 * pull runs on until the rollers are learned; a bench anchor (max free current / min free speed) against a loaded
 * calibration; learning at a 50 ms loop; early detector edges kept; the sim draws a DC-motor spin-up current
 */
public class DriverMapRound19Test {
    /** #1: a ball gripping just as the spin-up ends is a grip ("maybe loaded") */
    @Test
    public void aGripAsTheSpinUpEndsIsCounted() {
        int gripped = 0;
        for (double tau : new double[]{0.08, 0.12, 0.2}) {
            for (double arrival : new double[]{0.25, 0.30, 0.35, 0.40}) {
                String at = "tau " + tau + " arrival " + arrival;
                DriverMapHarness s = new DriverMapHarness();
                s.sim.rollerSpinTauS = tau;
                s.recalibrate();
                s.shootEmpty();
                assertTrue(at, s.aimAndOpen(6));
                assertFalse(at, s.logic.stackMaybeLoaded());
                int before = s.logic.gripEdges();
                s.sim.mouth.add(s.sim.t + arrival);
                s.in.rb = true;
                s.run(0.8);
                s.in.rb = false;
                s.run(0.3);
                if (s.sim.mouth.isEmpty()) {                 // the rollers took it
                    gripped++;
                    assertTrue(at + ": grip counted", s.logic.gripEdges() > before);
                    assertTrue(at + ": maybe loaded", s.logic.stackMaybeLoaded());
                }
            }
        }
        assertTrue("cases with a grip: " + gripped, gripped >= 8);
    }

    /** #2 (round 20: the pit calibration): slow-spinning rollers calibrate and still reach STACK EMPTY */
    @Test
    public void aColdRobotLearnsItsRollersWithinAFewVolleys() {
        for (double tau : new double[]{0.05, 0.2, 0.35, 0.5}) {
            DriverMapHarness s = new DriverMapHarness();
            s.sim.rollerSpinTauS = tau;
            s.sim.rollerSpeedNoise = 0.02;
            assertNull("tau " + tau, DriverMapLogic.validateCalibration(s.calibrate(), s.cfg));
            s.recalibrate();
            s.shootEmpty();
            assertFalse("tau " + tau, s.logic.stackMaybeLoaded());
        }
    }

    /** #3 (round 20): a pit calibration with a ball pressing the rollers (1.1 A) is refused; uncalibrated: A refused */
    @Test
    public void aLoadedCalibrationIsRejectedByTheBenchAnchor() {
        DriverMapHarness s = new DriverMapHarness(FieldConstants.Alliance.RED, true, false);
        s.tap("a");
        s.run(LR1Config.SCOOP_MOVE_S + 0.1);
        s.sim.rollerLoad = true;
        s.sim.rollerLoadSpeed = 0.9;                         // 0.5 + 0.35 + motor curve 0.25 = 1.1 A
        s.sim.rollerLoadAmps = 0.35;
        assertNotNull(DriverMapLogic.validateCalibration(s.calibrate(), s.cfg));
        s.sim.balls.clear();
        assertTrue(s.aimAndOpen(6));
        s.in.rb = true;
        s.runUntil(6, () -> s.logic.gate() != DriverMapLogic.Gate.OPEN);
        s.in.rb = false;
        s.tap("b");
        s.run(1);
        assertTrue(s.logic.stackMaybeLoaded());
        assertTrue(s.warning("ROLLERS NOT CALIBRATED"));
        s.tap("a");
        assertNotEquals(ScoopControl.Cmd.DEPLOY, s.out.scoop);
        s.run(0.2);
        assertNotEquals(ScoopControl.Cmd.DEPLOY, s.out.scoop);
    }

    /** #4 (round 20): at a 50 ms loop the pit calibration works and STACK EMPTY is reached */
    @Test
    public void learningWorksAtA50msLoop() {
        for (double tau : new double[]{0.05, 0.2}) {
            DriverMapHarness s = new DriverMapHarness();
            s.sim.dt = 0.05;
            s.sim.rollerSpinTauS = tau;
            s.recalibrate();
            s.shootEmpty();
            assertFalse("tau " + tau, s.logic.stackMaybeLoaded());
        }
    }

    private static TeleOpLogic.Inputs rollerSample(double t, double power, double amps, double vel) {
        TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
        in.t = t;
        in.hasRollers = true;
        in.rollerApplied = power;
        in.rollerAmpsPower = power;
        in.rollerAmps = amps;
        in.rollerSampleVel = vel;
        in.rollerVel = vel;
        return in;
    }

    /** #5: a brief load on the 0.4 -> 0.3 step that is gone before the speed settles: the early edge is kept */
    @Test
    public void anEarlyEdgeOnAPowerStepIsKept() {
        DriverMapLogic m = new DriverMapLogic(FieldConstants.Alliance.RED, new TeleOpConfig(), ShotTable.lr1());
        double free = LR1Config.freeTicksPerS(LR1Config.ROLLERS) * 0.87, t = 0;
        for (int i = 0; i < 30; i++) {
            m.update(rollerSample(t += 0.02, 0.4, 0.6, 0.4 * free));
        }
        int before = m.gripEdges();
        double v = 0.4 * free;
        for (int i = 0; i < 4; i++) {
            v += (0.3 * free - v) * 0.4;                     // slowing to the new power
            boolean load = i >= 1 && i <= 3;
            m.update(rollerSample(t += 0.02, 0.3, 0.5 + (load ? 0.7 : 0), v * (load ? 0.9 : 1)));
        }
        assertTrue("edge kept (" + before + " -> " + m.gripEdges() + ")", m.gripEdges() > before);
    }

    /** #6: with the DC-motor spin-up current, short RB taps after an empty volley stay "empty" */
    @Test
    public void shortTapsAfterAnEmptyVolleyStayEmpty() {
        int maybe = 0, n = 0;
        for (long seed = 1; seed <= 5; seed++) {
            DriverMapHarness s = new DriverMapHarness();
            s.sim.rng.setSeed(seed);
            s.shootEmpty();
            assertTrue(s.aimAndOpen(6));
            for (double hold : new double[]{0.02, 0.04, 0.06, 0.1}) {
                assertFalse(s.logic.stackMaybeLoaded());
                s.in.rb = true;
                s.run(hold);
                s.in.rb = false;
                s.run(0.4);
                n++;
                if (s.logic.stackMaybeLoaded()) {
                    maybe++;
                    s.shootEmpty();
                    assertTrue(s.aimAndOpen(6));
                }
            }
        }
        assertTrue(maybe + " of " + n + " taps gave 'maybe loaded'", maybe <= 1);
    }
}
