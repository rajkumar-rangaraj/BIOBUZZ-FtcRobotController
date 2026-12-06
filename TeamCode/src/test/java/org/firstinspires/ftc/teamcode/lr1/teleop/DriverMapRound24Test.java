package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.junit.Test;

import java.util.Arrays;

/**
 * review round 24: only JUDGED roller readings earn the clean inward dwell (an unjudged pull never clears "maybe
 * loaded"); the reverse-start exemption counts only real forward turning; any outward roller motion restarts the
 * STACK EMPTY window
 */
public class DriverMapRound24Test {
    private static final double FREE = LR1Config.freeTicksPerS(LR1Config.ROLLERS);

    /** #1: stamped 3.7 A taper readings with no paired speed: zero clean dwell, "maybe loaded" stays */
    @Test
    public void unjudgedReadingsEarnNoDwell() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.balls.clear();
        assertTrue(s.logic.stackMaybeLoaded());
        s.extra = i -> {
            if (i.rollerAmpsPower > 0) {
                i.rollerAmps = 3.7;
                i.rollerTaper = true;
                i.rollerSampleVel = Double.NaN;              // speed / current acquired too far apart
            }
        };
        assertTrue(s.aimAndOpen(6));
        s.in.rb = true;
        double maxDwell = 0;
        for (int i = 0; i < 300; i++) {
            s.step();
            maxDwell = Math.max(maxDwell, s.logic.rollerDwellS());
        }
        s.in.rb = false;
        assertEquals("clean dwell", 0, maxDwell, 1e-9);
        assertTrue(s.logic.stackMaybeLoaded());
    }

    private static TeleOpLogic.Inputs sample(double t, double applied, double power, double cmd, double segT0,
                                             double amps, double vel, double loopVel, boolean taper) {
        TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
        in.t = t;
        in.hasRollers = true;
        in.rollerApplied = applied;
        in.rollerAmpsPower = power;
        in.rollerAmpsCmd = cmd;
        in.rollerAmpsT = t - 0.02;
        in.rollerAmpsSegT0 = segT0;
        in.rollerAmps = amps;
        in.rollerSampleVel = vel;
        in.rollerVel = loopVel;
        in.rollerTaper = taper;
        return in;
    }

    /** #2: reverse -> standing (0 speed, 3.6 A, tapered) -> forward: no grip while standing; a later forward taper is */
    @Test
    public void standingDoesNotEndTheReverseExemption() {
        DriverMapLogic m = new DriverMapLogic(FieldConstants.Alliance.RED, new TeleOpConfig(), ShotTable.lr1());
        // spin-up current 3.1 A per unit deficit: a standing rotor at 0.3 draws 0.5 + 3.1 = 3.6 A (no excess)
        m.setRollerCalibration(new RollerCalibration(1, Arrays.asList(
                new RollerCalibration.Entry(0.3, 0.5, 0.87 * 0.3 * FREE, 3.1, 0.05, 0.003, 2.9, false),
                new RollerCalibration.Entry(0.4, 0.6, 0.87 * 0.4 * FREE, 3.3, 0.05, 0.003, 2.9, false))));
        double vf = 0.87 * 0.3 * FREE, t = 1;
        m.update(sample(t, 0, 0, 0, Double.NaN, Double.NaN, 0, 0, false));
        for (int i = 0; i < 10; i++) {
            m.update(sample(t += 0.02, -0.8, -0.8, -0.8, 1.0, 1.5, -1800, -1800, false));
        }
        double seg = t;
        int before = m.gripEdges();
        m.update(sample(t += 0.02, 0.3, -0.8, -0.8, 1.0, 1.5, -1800, -1500, false));
        for (int i = 0; i < 5; i++) {                        // standing: tapered, no speed
            m.update(sample(t += 0.02, 0.3, 0.3, 0.3, seg, 3.6, 0, 0, true));
        }
        assertEquals("standing taper ignored", before, m.gripEdges());
        for (int i = 0; i < 6; i++) {
            m.update(sample(t += 0.02, 0.3, 0.3, 0.3, seg, 0.5, vf, vf, false));
        }
        m.update(sample(t += 0.02, 0.28, 0.3, 0.3, seg, 0.5, vf, vf, true));
        assertTrue("a forward taper is a grip", m.gripEdges() > before);
    }

    /** #3: LT partway through the dwell and after a completed one: a fresh full gentle pull before STACK EMPTY */
    @Test
    public void anEjectRestartsTheWindow() {
        for (double ltAt : new double[]{0.15, 0.8}) {
            DriverMapHarness s = new DriverMapHarness();
            s.shootEmpty();
            s.tap("y");                                      // (nothing to clear; keeps the robot as after a volley)
            s.run(0.1);
            s.in.rt = 1;                                     // something came in: "maybe loaded"
            s.run(0.2);
            s.in.rt = 0;
            s.run(0.3);
            assertTrue(s.logic.stackMaybeLoaded());
            s.sim.balls.clear();
            s.sim.mouth.clear();
            assertTrue(s.aimAndOpen(6));
            s.in.rb = true;
            s.run(ltAt);
            s.in.lt = 1;
            s.run(0.2);
            assertEquals("LT at " + ltAt + ": dwell restarted", 0, s.logic.rollerDwellS(), 1e-9);
            assertEquals("LT at " + ltAt + ": travel restarted", 0, s.logic.emptyCreditTicks(), 1e-9);
            s.in.lt = 0;
            double freeIn = 0.5 * s.cfg.feedRollerPower * FREE, inS = 0;
            boolean empty = false;
            for (int i = 0; i < 400 && !empty; i++) {
                s.step();
                if (s.in.rollerApplied > 0 && s.in.rollerVel >= freeIn) {
                    inS += s.sim.dt;
                }
                empty = !s.logic.stackMaybeLoaded();
            }
            assertTrue("LT at " + ltAt + ": STACK EMPTY reached", empty);
            assertTrue("LT at " + ltAt + ": turning in " + inS + " s before it", inS >= s.cfg.gripToNipS - 0.021);
            assertFalse(s.sim.gripped);
        }
    }
}
