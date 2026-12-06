package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** review round 14: one test per bug (each failed before its fix) */
public class DriverMapRound14Test {
    private static boolean ballInside(DriverMapHarness s) {
        return !s.sim.balls.isEmpty() || s.sim.gripped || s.sim.atNip;
    }

    /** #1: a roller stall -> MotorGuard JAM with a ball in the grip: never "empty"; B still closes; A refused */
    @Test
    public void aRollerJamNeverMeansNothingIsGripped() {
        for (double stallS : new double[]{3.0, 1e6}) {
            DriverMapHarness s = new DriverMapHarness();
            s.tap("a");                                      // STOW
            s.run(0.7);
            s.sim.mouth.add(s.sim.t + 0.02);
            s.in.rt = 1;
            s.run(0.12);
            s.in.rt = 0;
            s.step();
            assertTrue(s.sim.gripped);
            assertTrue(s.aimAndOpen(6));
            s.sim.rollerStallUntil = s.sim.t + stallS;
            s.in.rb = true;
            boolean[] bad = {false};
            s.runUntil(6, () -> {
                bad[0] |= ballInside(s) && !s.logic.stackMaybeLoaded();
                return false;
            });
            String at = "stall " + stallS;
            assertFalse(at + ": STACK EMPTY with the ball in the grip", bad[0]);
            s.in.rb = false;
            s.tap("b");
            assertTrue(at + ": B still closes", s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
            s.tap("a");
            assertEquals(at, ScoopControl.State.STOWED, s.logic.scoop.state());
        }
    }

    /** #2: a sustained load after a grip (1.1 A at 80 % speed) must not become the free level: the next grip is seen */
    @Test
    public void aSustainedLoadDoesNotPoisonTheBaseline() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();                                      // round 18: a confirmed level first
        s.cfg.gripToNipS = 2.0;                              // a long gentle pull: the load lasts long enough to be learned
        assertTrue(s.aimAndOpen(6));
        s.sim.mouth.add(s.sim.t + 0.4);                      // a grip after a settled (learned) start ...
        s.sim.rollerLoadSpeed = 0.8;
        s.in.rb = true;
        s.run(0.5);
        s.sim.rollerLoad = true;                             // ... then a steady 1.1 A at 80 % speed
        s.run(1.6);
        s.in.rb = false;
        s.sim.rollerLoad = false;
        s.tap("b");
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        assertTrue(s.aimAndOpen(6));
        int before = s.logic.gripEdges();
        s.sim.mouth.add(s.sim.t);                            // the same grip on the next pull's first reading
        s.in.rb = true;
        s.run(0.3);
        assertTrue("grip seen (edges " + before + " -> " + s.logic.gripEdges() + ")", s.logic.gripEdges() > before);
    }

    /** #3: LT right after an unloaded RB pull reads 1.1 A (reverse): no grip, "maybe loaded" unchanged */
    @Test
    public void ejectCurrentIsNoGrip() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        assertFalse(s.logic.stackMaybeLoaded());
        assertTrue(s.aimAndOpen(6));
        s.in.rb = true;
        s.run(0.25);                                         // an unloaded gentle pull
        s.in.rb = false;
        s.extra = i -> {
            if (i.rollerAmpsPower < 0) {
                i.rollerAmps = 1.1;                          // the reverse current (read under the reverse power)
            }
        };
        s.in.lt = 1;
        s.run(0.3);
        assertFalse(s.logic.stackMaybeLoaded());
    }

    /** #4: the back-off ends when the flywheel is ready again but its dip baseline has not settled: no RETRACT yet */
    @Test
    public void retractOnlyWithASettledDipBaseline() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(2);
        double[] prev = {Double.NaN}, ref = {Double.NaN}, lastBad = {Double.NaN}, retractT = {Double.NaN};
        s.extra = i -> {
            if (s.logic.gate() == DriverMapLogic.Gate.BACK_OFF) {
                if (Double.isNaN(ref[0])) {
                    ref[0] = prev[0];
                }
                if (ref[0] - i.idxTicks < 38) {             // not yet the loop the back-off completes on
                    i.shooterRpm = i.shooterTargetRpm * 0.9;
                    i.shooterReady = false;
                    lastBad[0] = i.t;
                }
            }
            prev[0] = i.idxTicks;
        };
        s.tap("x");
        assertTrue(s.runUntil(6, () -> {
            if (s.out.blockerRetract && Double.isNaN(retractT[0])) {
                retractT[0] = s.in.t;
            }
            return !Double.isNaN(retractT[0]);
        }));
        assertTrue("RETRACT " + (retractT[0] - lastBad[0]) + " s after the last unsettled reading " + s.gateLog,
                retractT[0] - lastBad[0] >= 0.15 - 1e-9);
    }
}
