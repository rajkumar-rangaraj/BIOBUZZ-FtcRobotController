package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

/** review round 9: STACK EMPTY by verified forward distance, not time */
public class DriverMapRound9Test {
    /** (a) one ball low at the nip: "maybe loaded" until it has been shot, STACK EMPTY only after the rest of the path */
    @Test
    public void aBallStillOnItsWayUpIsNeverAnEmptyStack() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.mouth.add(s.sim.t + 0.1);
        s.in.rt = 1;
        s.run(0.8);                                          // the ball is gripped and waits at the nip
        s.in.rt = 0;
        s.step();
        assertTrue(s.logic.stackMaybeLoaded());
        assertTrue(s.aimAndOpen(6));
        s.in.rb = true;
        boolean[] clearedEarly = {false};
        boolean shot = s.runUntil(8, () -> {
            clearedEarly[0] |= !s.logic.stackMaybeLoaded() && s.sim.fired == 0;
            return s.sim.fired == 1;
        });
        assertTrue(s.logic.gateFault() + " " + s.gateLog, shot);
        assertFalse("never 'empty' while the ball was still coming up", clearedEarly[0]);
        assertTrue("STACK EMPTY after the rest of the path", s.runUntil(6, () -> !s.logic.stackMaybeLoaded()));
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    /** (b) a jam whose reading rocks +1 / 0 tick, RB tapped: rocking never adds forward distance - never "empty" */
    @Test
    public void rockingReadingsAgainstAJamNeverDeclareEmpty() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(3);
        s.tap("x");
        s.in.rb = true;
        assertTrue(s.runUntil(8, () -> s.sim.fired == 1));
        s.sim.idxForwardLimit = s.sim.idxTicks;
        double[] ref = {Double.NaN};
        int[] n = {0};
        s.extra = i -> {
            if (Double.isNaN(ref[0])) {
                ref[0] = i.idxTicks;
            }
            i.idxTicks = ref[0] + (n[0]++ % 2);              // +1, back, +1, back ...
        };
        boolean[] empty = {false};
        for (int k = 0; k < 40; k++) {
            s.in.rb = true;
            s.runUntil(0.08, () -> {
                empty[0] |= s.warning("STACK EMPTY");
                return false;
            });
            s.in.rb = false;
            s.runUntil(0.04, () -> {
                empty[0] |= s.warning("STACK EMPTY");
                return false;
            });
        }
        assertFalse(empty[0]);
        assertTrue(s.logic.stackMaybeLoaded());
    }

    /** (c) a normal full volley ends in STACK EMPTY, and then the scoop deploys with a tap */
    @Test
    public void aFullVolleyEndsEmptyAndTheScoopDeploysWithATap() {
        DriverMapHarness s = new DriverMapHarness();
        s.tap("a");                                          // STOW first (unknown start)
        s.run(LR1Config.SCOOP_MOVE_S + 0.1);
        s.preload(3);
        s.tap("x");
        s.in.rb = true;
        assertTrue(s.runUntil(10, () -> s.sim.fired == 3));
        assertTrue(s.runUntil(6, () -> s.warning("STACK EMPTY")));
        assertFalse(s.logic.stackMaybeLoaded());
        s.in.rb = false;
        s.tap("b");
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        s.set("a", true);
        s.step();
        assertEquals(ScoopControl.Cmd.DEPLOY, s.out.scoop);
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }
}
