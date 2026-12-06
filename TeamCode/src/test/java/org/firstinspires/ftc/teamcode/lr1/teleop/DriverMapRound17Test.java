package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * review round 17: grip judgements are self-referenced (this robot's own readings), so a real roller that is slower
 * than the spec or draws more free current still reaches STACK EMPTY; the harness now has such a roller (87 % speed,
 * spin-up) by default
 */
public class DriverMapRound17Test {
    /** #4: shot empty with a slower / hungrier roller: STACK EMPTY; then a real grip mid-pull is still seen */
    @Test
    public void realRollersStillReachStackEmptyAndStillSeeGrips() {
        for (double speed : new double[]{0.75, 0.85, 0.87, 1.0}) {
            for (double extraA : new double[]{0, 0.2}) {
                String at = "speed " + speed + " +" + extraA + " A";
                DriverMapHarness s = new DriverMapHarness();
                s.sim.rollerFreeSpeedFrac = speed;
                s.sim.rollerFreeAmpsExtra = extraA;
                s.recalibrate();                             // round 20: the pit calibration of THIS roller
                s.shootEmpty();                              // throws if STACK EMPTY never comes
                assertFalse(at, s.logic.stackMaybeLoaded());
                assertTrue(at, s.aimAndOpen(6));
                int before = s.logic.gripEdges();
                s.in.rb = true;
                s.run(0.25);                                 // a settled gentle pull ...
                s.sim.mouth.add(s.sim.t);                    // ... and a ball arrives in the middle of it
                s.run(0.3);
                assertTrue(at + ": grip seen", s.logic.gripEdges() > before);
                assertTrue(at, s.logic.stackMaybeLoaded());
            }
        }
    }

    /** #2: an unloaded power step 0.3 -> 0.4 (the rollers spin up again) is no grip */
    @Test
    public void anUnloadedPowerStepIsNoGrip() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        assertTrue(s.aimAndOpen(6));
        s.in.rb = true;
        s.run(0.2);
        int before = s.logic.gripEdges();
        s.in.rt = 1;                                         // 0.3 -> 0.4
        s.run(0.4);
        s.in.rt = 0;                                         // 0.4 -> 0.3
        s.run(0.3);
        assertEquals(before, s.logic.gripEdges());
    }

    /** #2: a grip during the spin-up after a power step is still seen (current rise) */
    @Test
    public void aGripDuringThePowerStepIsSeen() {
        DriverMapHarness s = new DriverMapHarness();
        s.learnRtLevel();                                    // round 18: judged against the confirmed RT level
        s.shootEmpty();
        assertTrue(s.aimAndOpen(6));
        s.in.rb = true;
        s.run(0.2);
        int before = s.logic.gripEdges();
        s.in.rt = 1;
        s.sim.mouth.add(s.sim.t + 0.02);                     // inside the spin-up to the new power
        s.run(0.3);
        assertTrue(s.logic.gripEdges() > before);
    }

    /** #3: the final powered reading (0.92 A) reaches a loop that comes 140 ms late: still judged -> maybe loaded */
    @Test
    public void aLateLoopStillJudgesTheFinalReading() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        assertTrue(s.aimAndOpen(6));
        assertFalse(s.logic.stackMaybeLoaded());
        s.in.rb = true;
        s.run(0.25);
        boolean[] done = {false};
        s.extra = i -> {
            if (!done[0] && i.rollerAmpsPower > 0 && i.rollerApplied == 0) {
                s.sim.t += 0.14;                             // a 140 ms hitch before this loop
                i.t = s.sim.t;
                i.rollerAmps = 0.92;
                done[0] = true;
            }
        };
        s.in.rb = false;
        s.run(0.3);
        assertTrue(done[0]);
        assertTrue(s.logic.stackMaybeLoaded());
    }
}
