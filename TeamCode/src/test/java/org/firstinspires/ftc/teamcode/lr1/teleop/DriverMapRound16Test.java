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
        s.run(0.2);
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

    /** #3: the 5-reading learning streak restarts on a power change; the speed floor and the current cap reject */
    @Test
    public void learningNeedsAStreakAtThatPowerAndBothLimits() {
        DriverMapLogic m = new DriverMapLogic(FieldConstants.Alliance.RED, new TeleOpConfig(), ShotTable.lr1());
        double t = 0;
        for (int i = 0; i < 50; i++) {                       // a steady 0.3 pull
            m.update(rollerSample(t += 0.02, 0.3, 0.50, 1.0));
        }
        assertTrue(Double.isFinite(m.learnedRollerFreeAmps(0.3)));
        m.update(rollerSample(t += 0.02, 0.4, 0.60, 1.0)); // (a) ONE qualifying 0.4 reading
        assertTrue("one reading at a new power is no streak", Double.isNaN(m.learnedRollerFreeAmps(0.4)));
        // (b) at 0.4: settled first (round 17: rollerSettleSamples steady readings), then a five-reading streak
        for (int i = 0; i < 3 + 5; i++) {
            m.update(rollerSample(t += 0.02, 0.4, 0.60, 1.0));
        }
        assertEquals(0.60, m.learnedRollerFreeAmps(0.4), 1e-9);

        DriverMapLogic slow = new DriverMapLogic(FieldConstants.Alliance.RED, new TeleOpConfig(), ShotTable.lr1());
        DriverMapLogic high = new DriverMapLogic(FieldConstants.Alliance.RED, new TeleOpConfig(), ShotTable.lr1());
        t = 0;
        // (c) round 17 (self-referenced): below the component check's speed floor (50 % of spec) - never learned; a
        // level that drifts up from 0.50 to 0.80 A - never learned above the first learned level + margin
        for (int i = 0; i < 50; i++) {
            t += 0.02;
            slow.update(rollerSample(t, 0.3, 0.50, 0.45));
            high.update(rollerSample(t, 0.3, 0.50 + 0.30 * i / 49.0, 1.0));
        }
        assertTrue("below the speed floor", Double.isNaN(slow.learnedRollerFreeAmps(0.3)));
        // the first level is learned after settle + streak (~0.55 A): it may follow up to that + 0.15 A, never to 0.80 A
        assertTrue("no ratchet: " + high.learnedRollerFreeAmps(0.3), high.learnedRollerFreeAmps(0.3) <= 0.72);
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
