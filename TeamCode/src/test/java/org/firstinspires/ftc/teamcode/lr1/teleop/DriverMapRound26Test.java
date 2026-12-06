package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.junit.Test;

import java.util.Arrays;
import java.util.Random;

/**
 * review round 26: an unresolved (unjudged) pull tail restarts only the DISTANCE, not the gentle pull - the blocker
 * still closes ("roller readings not judged") while staying "maybe loaded"; a negative paired speed makes the current
 * segment a reversing one (no from-rest spin-up cap)
 */
public class DriverMapRound26Test {
    private static final double FREE = LR1Config.freeTicksPerS(LR1Config.ROLLERS);

    /** #1: 100 % / 90 % of the roller speed readings dropped, 20 / 50 ms: closes within ~3 s, still maybe loaded */
    @Test
    public void unjudgedPullsStillCloseTheBlocker() {
        for (double dt : new double[]{0.02, 0.05}) {
            for (double drop : new double[]{1.0, 0.9}) {
                String at = "dt " + dt + " drop " + drop;
                DriverMapHarness s = new DriverMapHarness();
                s.sim.dt = dt;
                s.recalibrate();
                s.sim.balls.clear();
                Random r = new Random(7);
                s.extra = i -> {
                    if (i.rollerAmpsPower > 0 && r.nextDouble() < drop) {
                        i.rollerSampleVel = Double.NaN;
                    }
                };
                assertTrue(at, s.aimAndOpen(8));
                s.in.rb = true;
                double t0 = s.sim.t;
                boolean[] note = {false};
                boolean closed = s.runUntil(6, () -> {
                    note[0] |= s.warning("roller readings not judged");
                    return s.logic.gate() == DriverMapLogic.Gate.CLOSING || s.logic.gate() == DriverMapLogic.Gate.CLOSED;
                });
                assertTrue(at + ": closed " + s.gateLog, closed);
                assertTrue(at + ": within ~3 s (" + (s.sim.t - t0) + ")", s.sim.t - t0 <= 3.5);
                assertTrue(at + ": note", note[0]);
                assertTrue(at, s.logic.stackMaybeLoaded());
            }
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
        in.rollerAmpsT = t - 0.05;
        in.rollerAmpsSegT0 = segT0;
        in.rollerAmps = amps;
        in.rollerSampleVel = vel;
        in.rollerVel = loopVel;
        return in;
    }

    /** #2: 50 ms; the loop-speed read before the pull was 0, the first paired sample turns out (-300, 3.6 A): no grip */
    @Test
    public void aNegativePairedSampleMakesTheSegmentReversing() {
        DriverMapLogic m = new DriverMapLogic(FieldConstants.Alliance.RED, new TeleOpConfig(), ShotTable.lr1());
        m.setRollerCalibration(new RollerCalibration(1, Arrays.asList(
                new RollerCalibration.Entry(0.3, 0.5, 0.87 * 0.3 * FREE, 3.1, 0.05, 0.003, 2.9, false),
                new RollerCalibration.Entry(0.4, 0.6, 0.87 * 0.4 * FREE, 3.3, 0.05, 0.003, 2.9, false))));
        double t = 1;
        m.update(sample(t, 0, 0, 0, Double.NaN, Double.NaN, 0, 0));
        m.update(sample(t += 0.05, 0.3, 0, 0, Double.NaN, Double.NaN, Double.NaN, 0));   // pull starts; speed read 0
        double seg = t - 0.05;
        int before = m.gripEdges();
        m.update(sample(t += 0.05, 0.3, 0.3, 0.3, seg, 3.6, -300, -200));     // still turning out (coasting)
        m.update(sample(t += 0.05, 0.3, 0.3, 0.3, seg, 3.4, 50, 120));        // just forward again, plugging current
        m.update(sample(t += 0.05, 0.3, 0.3, 0.3, seg, 3.0, 200, 260));
        assertEquals(before, m.gripEdges());
    }
}
