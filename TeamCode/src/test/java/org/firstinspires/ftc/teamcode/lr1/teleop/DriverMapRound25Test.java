package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.junit.Test;

import java.util.Arrays;
import java.util.Random;

/**
 * review round 25: unjudged (unpaired) inward roller readings are UNKNOWN -> "maybe loaded"; LT on the STACK EMPTY
 * threshold loop suppresses it; an unresolved reversal survives inward power changes
 */
public class DriverMapRound25Test {
    private static final double FREE = LR1Config.freeTicksPerS(LR1Config.ROLLERS);

    /** #1: confirmed empty; a short RB pull whose paired speeds are dropped grips a ball: the A tap is refused */
    @Test
    public void anUnjudgedPullWithAGripBlocksTheScoop() {
        DriverMapHarness s = new DriverMapHarness();
        s.tap("a");
        s.run(LR1Config.SCOOP_MOVE_S + 0.1);
        s.shootEmpty();
        assertFalse(s.logic.stackMaybeLoaded());
        assertTrue(s.aimAndOpen(6));
        s.extra = i -> {
            if (i.rollerAmpsPower > 0) {
                i.rollerSampleVel = Double.NaN;              // every paired speed dropped (hub slow)
            }
        };
        s.sim.mouth.add(s.sim.t);
        s.in.rb = true;
        s.run(0.1);
        s.in.rb = false;
        s.run(0.2);
        s.extra = i -> { };
        s.tap("b");
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        assertTrue(s.logic.stackMaybeLoaded());
        s.tap("a");
        assertNotEquals(ScoopControl.Cmd.DEPLOY, s.out.scoop);
    }

    /** #1 (Opus): 50 ms loop, the last powered reading skewed (no speed) with 1.31 A: maybe loaded */
    @Test
    public void aSkewedLastReadingIsMaybeLoaded() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.dt = 0.05;
        s.recalibrate();
        s.shootEmpty();
        assertTrue(s.aimAndOpen(6));
        assertFalse(s.logic.stackMaybeLoaded());
        boolean[] done = {false};
        s.extra = i -> {
            if (!done[0] && i.rollerAmpsPower > 0 && i.rollerApplied == 0) {
                i.rollerAmps = 1.31;
                i.rollerSampleVel = Double.NaN;
                done[0] = true;
            }
        };
        s.in.rb = true;
        s.run(0.3);
        s.in.rb = false;
        s.run(0.4);
        assertTrue(done[0]);
        assertTrue(s.logic.stackMaybeLoaded());
    }

    /** #1: 10 / 20 / 50 / 70 % of the readings skewed at random: never a ball inside while "empty" (beyond the lag) */
    @Test
    public void randomSkewNeverHidesABall() {
        for (double p : new double[]{0.1, 0.2, 0.5, 0.7}) {
            for (long seed = 1; seed <= 3; seed++) {
                DriverMapHarness s = new DriverMapHarness();
                Random r = new Random(seed * 31 + (long) (p * 100));
                s.shootEmpty();
                s.extra = i -> {
                    if (i.rollerAmpsPower > 0 && r.nextDouble() < p) {
                        i.rollerSampleVel = Double.NaN;
                    }
                };
                int bad = 0, worst = 0;
                for (int cycle = 0; cycle < 4; cycle++) {
                    assertTrue(s.aimAndOpen(8));
                    s.sim.mouth.add(s.sim.t + 0.05 + 0.3 * r.nextDouble());
                    s.in.rb = true;
                    for (int k = 0; k < 120; k++) {
                        s.step();
                        boolean inside = s.sim.gripped || s.sim.atNip || !s.sim.balls.isEmpty();
                        bad = inside && !s.logic.stackMaybeLoaded() ? bad + 1 : 0;
                        worst = Math.max(worst, bad);
                    }
                    s.in.rb = false;
                    s.tap("b");
                    s.run(1);
                }
                assertTrue("p " + p + " seed " + seed + ": a ball inside while 'empty' for " + worst + " loops",
                        worst <= 3);
            }
        }
    }

    /** #2: LT starts on exactly the loop the STACK EMPTY distance would be crossed: no STACK EMPTY */
    @Test
    public void ltOnTheThresholdLoopSuppressesStackEmpty() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(1);
        s.tap("x");
        s.in.rb = true;
        assertTrue(s.runUntil(8, () -> s.sim.fired == 1));
        boolean[] started = {false};
        s.extra = i -> {
            double max = s.logic.emptyMaxTicks();
            if (!started[0] && Double.isFinite(max) && i.idxTicks > max
                    && s.logic.emptyCreditTicks() + (i.idxTicks - max) >= s.logic.emptyTravelTicks()) {
                started[0] = true;
            }
            if (started[0]) {
                i.lt = 1;                                    // the driver ejects from the crossing loop on
            }
        };
        s.run(3);
        assertTrue("the crossing loop was reached", started[0]);
        assertFalse(s.warning("STACK EMPTY"));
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

    /** #3: LT -> RT -> gentle, standing: the reversal stays unresolved (taper ignored); a later forward taper counts */
    @Test
    public void aReversalSurvivesPowerChanges() {
        DriverMapLogic m = new DriverMapLogic(FieldConstants.Alliance.RED, new TeleOpConfig(), ShotTable.lr1());
        m.setRollerCalibration(new RollerCalibration(1, Arrays.asList(
                new RollerCalibration.Entry(0.3, 0.5, 0.87 * 0.3 * FREE, 3.1, 0.05, 0.003, 2.9, false),
                new RollerCalibration.Entry(0.4, 0.6, 0.87 * 0.4 * FREE, 3.3, 0.05, 0.003, 2.9, false))));
        double vf = 0.87 * 0.3 * FREE, t = 1;
        m.update(sample(t, 0, 0, 0, Double.NaN, Double.NaN, 0, 0, false));
        for (int i = 0; i < 10; i++) {                       // LT
            m.update(sample(t += 0.02, -0.8, -0.8, -0.8, 1.0, 1.5, -1800, -1800, false));
        }
        double rt = t;
        int before = m.gripEdges();
        m.update(sample(t += 0.02, 0.4, -0.8, -0.8, 1.0, 1.5, -1800, -1500, false));   // RT
        m.update(sample(t += 0.02, 0.4, 0.4, 0.4, rt, 3.9, -400, -200, true));
        for (int i = 0; i < 3; i++) {                        // RT, standing
            m.update(sample(t += 0.02, 0.4, 0.4, 0.4, rt, 3.9, 0, 0, true));
        }
        double gentle = t;
        for (int i = 0; i < 4; i++) {                        // gentle, standing
            m.update(sample(t += 0.02, 0.3, i == 0 ? 0.4 : 0.3, i == 0 ? 0.4 : 0.3, i == 0 ? rt : gentle, 3.6, 0, 0,
                    true));
        }
        assertEquals("standing tapers during the unresolved reversal are ignored", before, m.gripEdges());
        for (int i = 0; i < 6; i++) {
            m.update(sample(t += 0.02, 0.3, 0.3, 0.3, gentle, 0.5, vf, vf, false));
        }
        m.update(sample(t += 0.02, 0.28, 0.3, 0.3, gentle, 0.5, vf, vf, true));
        assertTrue("a forward taper counts", m.gripEdges() > before);
    }
}
