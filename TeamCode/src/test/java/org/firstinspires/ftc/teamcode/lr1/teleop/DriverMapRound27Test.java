package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * review round 27: only a CLEARLY outward first reading makes a pull "reversing" (encoder jitter must not switch off
 * the from-rest spin-up cap); an interrupted unjudged gentle pull resumes until the ball had its full inward time
 */
public class DriverMapRound27Test {
    /** #1: a ball pressing on the rollers (60 % speed), first paired reading 0 / -1 / -5 / -20: never "empty" */
    @Test
    public void jitterAtThePullStartDoesNotHideAPressingBall() {
        for (double dt : new double[]{0.02, 0.05}) {
            for (double v0 : new double[]{0, -1, -5, -20}) {
                String at = "dt " + dt + " first speed " + v0;
                DriverMapHarness s = new DriverMapHarness();
                s.sim.dt = dt;
                s.recalibrate();
                s.shootEmpty();
                assertTrue(at, s.aimAndOpen(6));
                s.sim.rollerLoad = true;                     // pressing from the very first reading
                s.sim.rollerLoadSpeed = 0.6;
                s.sim.rollerLoadAmps = 0;
                boolean[] first = {true};
                s.extra = i -> {
                    if (first[0] && i.rollerAmpsPower > 0 && Double.isFinite(i.rollerSampleVel)) {
                        i.rollerSampleVel = v0;
                        first[0] = false;
                    }
                };
                s.in.rb = true;
                s.run(2.5);
                s.in.rb = false;
                s.run(0.5);
                assertTrue(at + ": maybe loaded", s.logic.stackMaybeLoaded());
            }
        }
    }

    /** #2: a brief RB press grips a ball (paired speeds dropped), paused (7 Dec: LB), resumed: fed and fired first */
    @Test
    public void anInterruptedUnjudgedPullResumes() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        s.extra = i -> {
            if (i.rollerAmpsPower > 0) {
                i.rollerSampleVel = Double.NaN;              // every paired speed dropped
            }
        };
        assertTrue(s.aimAndOpen(6));
        s.sim.mouth.add(s.sim.t);
        s.in.rb = true;
        s.run(0.1);
        s.in.rb = false;
        s.in.lb = true;
        s.run(0.3);
        int fired0 = s.sim.fired;
        s.in.lb = false;
        int[] firedAtEmpty = {-1};
        assertTrue(s.runUntil(8, () -> {
            if (s.warning("STACK EMPTY") && firedAtEmpty[0] < 0) {
                firedAtEmpty[0] = s.sim.fired;
            }
            return firedAtEmpty[0] >= 0;
        }));
        assertEquals("the ball was fed and fired before STACK EMPTY", fired0 + 1, firedAtEmpty[0]);
        assertTrue(s.logic.stackMaybeLoaded());
    }
}
