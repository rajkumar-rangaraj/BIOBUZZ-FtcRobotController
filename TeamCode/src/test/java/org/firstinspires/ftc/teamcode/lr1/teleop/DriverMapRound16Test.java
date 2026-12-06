package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.junit.Test;

/** review round 16: one test per bug (each failed before its fix) */
public class DriverMapRound16Test {
    /** a grip arriving exactly on the loop the roller power changes (0.3 -> 0.4 and 0.4 -> 0.3) is seen */
    @Test
    public void aGripOnAPowerChangeIsSeen() {
        for (boolean up : new boolean[]{true, false}) {
            DriverMapHarness s = new DriverMapHarness();
            s.learnRtLevel();                                // round 18: confirmed levels at both powers
            s.shootEmpty();
            assertTrue(s.aimAndOpen(6));
            s.in.rb = true;                                  // gentle 0.3
            if (!up) {
                s.in.rt = 1;                                 // RT 0.4 first
            }
            s.run(0.2);
            int before = s.logic.gripEdges();
            s.sim.mouth.add(s.sim.t);                        // the ball arrives on the change loop
            s.in.rt = up ? 1 : 0;
            s.run(0.3);
            assertTrue((up ? "0.3 -> 0.4" : "0.4 -> 0.3") + ": grip seen (" + before + " -> "
                    + s.logic.gripEdges() + ")", s.logic.gripEdges() > before);
        }
    }

    /** #2: the rollers stop; their last powered reading alone (0.92 A vs 0.50 A) means "maybe loaded" */
    @Test
    public void aHighFinalPoweredReadingMeansMaybeLoaded() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        assertTrue(s.aimAndOpen(6));
        assertFalse(s.logic.stackMaybeLoaded());
        s.in.rb = true;
        s.run(0.4);                                          // round 19: past the sim's DC-motor spin-up current
        boolean[] done = {false};
        s.extra = i -> {
            if (!done[0] && i.rollerAmpsPower > 0 && i.rollerApplied == 0) {
                i.rollerAmps = 0.92;                         // the final powered reading (one loop late)
                done[0] = true;
            }
        };
        s.in.rb = false;
        s.run(0.3);
        assertTrue(done[0]);
        assertTrue(s.logic.stackMaybeLoaded());
    }

    private static TeleOpLogic.Inputs rollerSample(double t, double power, double amps, double velFrac) {
        TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
        in.t = t;
        in.hasRollers = true;
        in.rollerApplied = power;
        in.rollerAmpsPower = power;
        in.rollerAmps = amps;
        double vel = velFrac * power * LR1Config.freeTicksPerS(LR1Config.ROLLERS);
        in.rollerSampleVel = vel;
        in.rollerVel = vel;
        return in;
    }

    /** one direct-input pull: n powered readings, then the final (stopped) reading and idle loops; returns t */
    private static double pull(DriverMapLogic m, double t, double power, double amps, double velFrac, int n) {
        for (int i = 0; i < n; i++) {
            m.update(rollerSample(t += 0.02, power, amps, velFrac));
        }
        TeleOpLogic.Inputs stop = rollerSample(t += 0.02, power, amps, velFrac);
        stop.rollerApplied = 0;                              // stopped; this reading was taken under the power
        m.update(stop);
        for (int i = 0; i < 10; i++) {
            TeleOpLogic.Inputs idle = rollerSample(t += 0.02, 0, 0, 0);
            m.update(idle);
        }
        return t;
    }

    /**
     * #3 (round 18 semantics): a level comes from a CLEAN pull's settled readings - PROVISIONAL; a second agreeing
     * clean pull CONFIRMS it; a disagreeing one replaces the provisional level; below the component check's speed
     * floor nothing is learned
     */
    @Test
    public void learningNeedsAStreakAtThatPowerAndBothLimits() {
        DriverMapLogic m = new DriverMapLogic(FieldConstants.Alliance.RED, new TeleOpConfig(), ShotTable.lr1());
        double t = pull(m, 0, 0.3, 0.50, 1.0, 25);
        assertEquals(0.50, m.rollerLevelAmps(0.3), 1e-9);
        assertFalse("one pull = provisional", m.rollerLevelConfirmed(0.3));
        t = pull(m, t, 0.3, 0.75, 1.0, 25);                  // disagrees: replaces the provisional level
        assertEquals(0.75, m.rollerLevelAmps(0.3), 1e-9);
        assertFalse(m.rollerLevelConfirmed(0.3));
        t = pull(m, t, 0.3, 0.52, 1.0, 25);
        t = pull(m, t, 0.3, 0.50, 1.0, 25);                  // two agreeing clean pulls: confirmed
        assertTrue(m.rollerLevelConfirmed(0.3));
        assertEquals(0.51, m.rollerLevelAmps(0.3), 1e-9);
        assertTrue("a pull at another power is no level here", Double.isNaN(m.rollerLevelAmps(0.4)));

        DriverMapLogic slow = new DriverMapLogic(FieldConstants.Alliance.RED, new TeleOpConfig(), ShotTable.lr1());
        t = pull(slow, 0, 0.3, 0.50, 0.45, 25);
        pull(slow, t, 0.3, 0.50, 0.45, 25);
        assertTrue("below the speed floor", Double.isNaN(slow.rollerLevelAmps(0.3)));
    }

    /** #4: the sim honours readRollerAmps: a loop that did not read the current hands NaN to the next logic loop */
    @Test
    public void aSkippedCurrentReadIsNaN() {
        DriverMapHarness s = new DriverMapHarness();
        s.run(0.5);                                          // rollers idle: no current read
        assertFalse(s.out.readRollerAmps);
        s.step();
        assertTrue("skipped read -> NaN, got " + s.in.rollerAmps, Double.isNaN(s.in.rollerAmps));
        s.in.rt = 1;
        s.run(0.1);
        assertTrue(s.out.readRollerAmps);
        assertTrue(Double.isFinite(s.in.rollerAmps));
    }
}
