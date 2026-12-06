package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * review round 15 (the harness now reports the roller current like the robot: read one loop earlier, under the power
 * before, together with the speed of that moment)
 */
public class DriverMapRound15Test {
    /** #1: power changes (gentle 0.3 -> RT 0.4 -> gentle, LT reverse -> RT): no false grip; a real grip is seen */
    @Test
    public void powerTransitionsGiveNoFalseGripButARealOneIsSeen() {
        DriverMapHarness s = new DriverMapHarness();
        s.learnRtLevel();                                    // round 18: confirmed levels at both powers
        s.shootEmpty();
        assertTrue(s.aimAndOpen(6));
        int g0 = s.logic.gripEdges();
        s.in.rb = true;
        s.run(0.2);                                          // gentle pull
        s.in.rt = 1;
        s.run(0.3);                                          // RT 0.4
        s.in.rt = 0;
        s.run(0.2);                                          // back to the gentle pull
        s.in.rb = false;
        s.in.lt = 1;
        s.run(0.2);                                          // reverse
        s.in.lt = 0;
        s.in.rt = 1;
        s.run(0.3);                                          // reverse -> forward
        s.in.rt = 0;
        s.run(0.3);
        assertEquals("no false grip on the transitions", g0, s.logic.gripEdges());
        s.sim.mouth.add(s.sim.t + 0.1);
        s.in.rt = 1;
        s.run(0.4);
        assertTrue("a real grip is still seen", s.logic.gripEdges() > g0);
    }

    /** #2: a slow drift 0.5 -> 1.0 A over 5 s (80 % speed) is never learned as free running: a 1.1 A grip is seen */
    @Test
    public void aSlowDriftDoesNotRatchetTheBaseline() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();                                      // round 18: a confirmed level first
        s.cfg.gripToNipS = 10.0;                             // one long gentle pull
        assertTrue(s.aimAndOpen(6));
        s.sim.rollerLoad = true;
        s.sim.rollerLoadSpeed = 0.8;
        s.in.rb = true;
        for (int i = 0; i <= 250; i++) {                     // +0 .. +0.5 A over 5 s
            s.sim.rollerLoadAmps = 0.5 * i / 250;
            s.step();
        }
        s.in.rb = false;
        s.sim.rollerLoad = false;
        s.tap("b");
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        assertTrue(s.aimAndOpen(6));
        int before = s.logic.gripEdges();
        s.sim.mouth.add(s.sim.t);                            // a 1.1 A grip on the next pull's first reading
        s.in.rb = true;
        s.run(0.3);
        assertTrue("grip seen (edges " + before + " -> " + s.logic.gripEdges() + ")", s.logic.gripEdges() > before);
    }

    /** #3: a shot gate (speed) comes back on exactly the loop the back-off completes: no RETRACT before gateOkS */
    @Test
    public void backOffCompletionNeedsTheSteadyGate() {
        DriverMapHarness s = new DriverMapHarness();
        s.cfg.leadEnabled = false;                           // the reported speed then changes only the speed gate,
        s.cfg.releaseLeadS = 0;                              // not the aim
        s.preload(2);
        double[] lastBad = {Double.NaN}, retractT = {Double.NaN};
        s.extra = i -> {
            double ref = s.logic.backOffRefTicks();
            if (s.logic.gate() == DriverMapLogic.Gate.BACK_OFF && !(ref - i.idxTicks >= 40)) {
                i.vy = 40;                                   // too fast (straight toward the CELL: no aim change)
                lastBad[0] = i.t;
            }
        };
        s.tap("x");
        assertTrue(s.runUntil(6, () -> {
            if (s.out.blockerRetract && Double.isNaN(retractT[0])) {
                retractT[0] = s.in.t;
            }
            return !Double.isNaN(retractT[0]);
        }));
        assertTrue("RETRACT " + (retractT[0] - lastBad[0]) + " s after the last failing gate " + s.gateLog,
                retractT[0] - lastBad[0] >= s.logic.gateOkS - 1e-9);
    }

    /** #4: a roller JAM cleared with Y (the sim's guard reset): after a clean window STACK EMPTY comes again */
    @Test
    public void aClearedRollerJamCanReachStackEmptyAgain() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();                                      // round 18: a confirmed level first
        assertTrue(s.aimAndOpen(6));
        s.sim.rollerStallUntil = 1e9;                        // permanent stall -> the guard JAMs
        s.in.rb = true;
        assertTrue(s.runUntil(4, () -> s.warning("ROLLER JAM")));
        s.in.rb = false;
        s.tap("b");
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        s.sim.rollerStallUntil = -1e9;                       // freed by hand
        s.run(2.1);
        s.tap("y");
        s.step();                                            // the OpMode reset the guard after that loop
        assertFalse(s.warning("ROLLER JAM"));
        assertTrue(s.logic.stackMaybeLoaded());
        assertTrue(s.aimAndOpen(6));
        s.in.rb = true;
        assertTrue("STACK EMPTY after a clean window", s.runUntil(8, () -> !s.logic.stackMaybeLoaded()));
    }

    /** #5: a 2-loop RB tap on an empty robot: the power-0 first reading of the pull is no grip ("empty" stays) */
    @Test
    public void aVeryShortTapIsNoGrip() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        assertTrue(s.aimAndOpen(6));
        assertFalse(s.logic.stackMaybeLoaded());
        s.in.rb = true;
        s.run(0.04);
        s.in.rb = false;
        s.run(0.3);
        assertFalse(s.logic.stackMaybeLoaded());
    }
}
