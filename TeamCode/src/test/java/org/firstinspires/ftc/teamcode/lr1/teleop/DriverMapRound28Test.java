package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.junit.Test;

import java.util.Arrays;
import java.util.Random;

/**
 * review round 28: the unjudged-pull cap is back (a few dropped readings must not stop the gentle pull before the clean
 * dwell); dwell is credited by the sample's own powered interval; a small negative speed before a pull is standing
 */
public class DriverMapRound28Test {
    private static final double FREE = LR1Config.freeTicksPerS(LR1Config.ROLLERS);

    /** one empty window: open, RB until STACK EMPTY closes it, B; true = "maybe loaded" cleared */
    private static boolean emptyWindow(DriverMapHarness s) {
        s.in.rt = 1;                                         // something may have come in: "maybe loaded"
        s.run(0.1);
        s.in.rt = 0;
        s.run(0.3);
        assertTrue(s.aimAndOpen(8));
        s.in.rb = true;
        s.runUntil(8, () -> s.logic.gate() != DriverMapLogic.Gate.OPEN);
        s.in.rb = false;
        boolean cleared = !s.logic.stackMaybeLoaded();
        s.tap("b");
        s.run(1);
        return cleared;
    }

    /** #1: ~5 % dropped paired speeds at 20 / 50 ms on an empty calibrated robot: "maybe loaded" clears in most windows */
    @Test
    public void aFewDroppedReadingsStillClear() {
        int cleared = 0, n = 0;
        for (double dt : new double[]{0.02, 0.05}) {
            DriverMapHarness s = new DriverMapHarness();
            s.sim.dt = dt;
            s.recalibrate();
            s.sim.balls.clear();
            Random r = new Random(5);
            s.extra = i -> {
                if (i.rollerAmpsPower > 0 && r.nextDouble() < 0.05) {
                    i.rollerSampleVel = Double.NaN;
                }
            };
            for (int k = 0; k < 15; k++) {
                n++;
                if (emptyWindow(s)) {
                    cleared++;
                }
            }
        }
        assertTrue(cleared + " of " + n + " windows cleared", cleared >= 25);
    }

    /**
     * #2: intact readings, fast spin-up (turning on the first powered loop): a volley whose gentle pulls restart while
     * the dwell counts (after each shot) clears "maybe loaded" with no "hub slow" note
     */
    @Test
    public void theFirstPoweredLoopEarnsNoDwellFromAnUnpoweredReading() {
        for (double tau : new double[]{0.005, 0.01}) {
            DriverMapHarness s = new DriverMapHarness();
            s.sim.rollerSpinTauS = tau;
            s.recalibrate();
            s.preload(2);
            boolean[] note = {false};
            s.in.rt = 1;
            s.run(0.1);
            s.in.rt = 0;
            s.run(0.3);
            assertTrue(s.aimAndOpen(8));
            s.in.rb = true;
            s.runUntil(10, () -> {
                note[0] |= s.warning("hub slow");
                return s.logic.gate() != DriverMapLogic.Gate.OPEN;
            });
            assertFalse("tau " + tau, note[0]);
            assertFalse("tau " + tau + " cleared", s.logic.stackMaybeLoaded());
        }
    }

    private static TeleOpLogic.Inputs sample(double t, double applied, double power, double cmd, double segT0,
                                             double amps, double vel, double loopVel) {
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
        return in;
    }

    /** #3: a small negative speed (-5) on the loop before the pull is standing: a taper early in the pull counts */
    @Test
    public void aSmallNegativeStartIsStanding() {
        DriverMapLogic m = new DriverMapLogic(FieldConstants.Alliance.RED, new TeleOpConfig(), ShotTable.lr1());
        m.setRollerCalibration(new RollerCalibration(1, Arrays.asList(
                new RollerCalibration.Entry(0.3, 0.5, 0.87 * 0.3 * FREE, 2.5, 0.05, 0.003, 2.5, false),
                new RollerCalibration.Entry(0.4, 0.6, 0.87 * 0.4 * FREE, 3.3, 0.05, 0.003, 2.9, false))));
        double vf = 0.87 * 0.3 * FREE, t = 1;
        m.update(sample(t, 0, 0, 0, Double.NaN, Double.NaN, -5, -5));
        m.update(sample(t += 0.02, 0.3, 0, 0, Double.NaN, Double.NaN, -5, -5));   // pull starts; speed read -5
        double seg = t - 0.02;
        int before = m.gripEdges();
        for (int i = 1; i <= 2; i++) {                       // free spin-up along the calibrated curve
            double age = 0.02 * i, d = Math.exp(-(age - 0.003) / 0.05);
            TeleOpLogic.Inputs in = sample(t += 0.02, 0.3, 0.3, 0.3, seg, 0.5 + 2.5 * d, vf * (1 - d), vf * (1 - d));
            in.rollerTaper = i == 2;                         // a ball: the guard tapers on the 2nd forward reading
            m.update(in);
        }
        assertTrue("grip (" + before + " -> " + m.gripEdges() + ")", m.gripEdges() > before);
    }
}
