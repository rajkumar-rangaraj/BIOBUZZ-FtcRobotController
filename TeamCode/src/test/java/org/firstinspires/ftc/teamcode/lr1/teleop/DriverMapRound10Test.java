package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

/** review round 10: one test per bug (each failed before its fix) */
public class DriverMapRound10Test {
    /** #1: a ball only gripped by the rollers (short RT tap) is carried in by RB, shot, and only then "empty" */
    @Test
    public void aBallLeftInTheRollersIsFedInAndShotBeforeEmpty() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.mouth.add(s.sim.t + 0.02);
        s.in.rt = 1;
        s.run(0.12);                                         // gripped, not yet at the nip
        s.in.rt = 0;
        s.step();
        assertTrue("the ball is still in the rollers", s.sim.gripped);
        assertTrue(s.aimAndOpen(6));
        s.in.rb = true;
        boolean[] clearedEarly = {false};
        boolean shot = s.runUntil(10, () -> {
            clearedEarly[0] |= !s.logic.stackMaybeLoaded() && s.sim.fired == 0;
            return s.sim.fired == 1;
        });
        assertTrue(s.logic.gateFault() + " " + s.gateLog, shot);
        assertFalse("never 'empty' with a ball in the rollers", clearedEarly[0]);
        s.in.rb = false;
        s.tap("b");
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        assertTrue("maybe loaded (the scoop warns)", s.logic.stackMaybeLoaded());
        s.tap("x");                                          // shoot it empty: RB until STACK EMPTY
        s.in.rb = true;
        assertTrue(s.runUntil(10, () -> !s.logic.stackMaybeLoaded()));
        s.in.rb = false;
        s.tap("b");
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        s.set("a", true);
        s.step();
        assertEquals(ScoopControl.Cmd.DEPLOY, s.out.scoop);
        assertFalse(s.logic.lastButton().contains("balls may be inside"));
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    /** #2: RT starts on exactly the loop the STACK EMPTY distance would be crossed: no STACK EMPTY, the volley goes on */
    @Test
    public void rtOnTheThresholdLoopSuppressesStackEmpty() {
        DriverMapHarness s = new DriverMapHarness();
        s.logic.volleyMaxS = 30;                             // about RT, not the 8 s SHOOT ALL deadline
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
                i.rt = 1;                                    // the driver starts intake on the crossing loop
            }
        };
        s.run(6);
        assertTrue("the crossing loop was reached", started[0]);
        assertFalse(s.warning("STACK EMPTY"));
        assertTrue(s.logic.stackMaybeLoaded());
        assertEquals(DriverMapLogic.Gate.OPEN, s.logic.gate());
    }
}
