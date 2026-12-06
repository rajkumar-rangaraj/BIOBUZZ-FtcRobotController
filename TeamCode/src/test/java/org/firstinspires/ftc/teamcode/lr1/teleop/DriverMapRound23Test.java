package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.junit.Test;

import java.io.File;
import java.util.Arrays;

/**
 * review round 23: a tapered RT run never makes the file unreadable (finite peak + its own taper flag; the save
 * round-trips and validates first); the reverse-start taper exemption ends once the rollers run forward; a reading
 * without its own paired speed is not judged; a reverse coast earns no inward dwell
 */
public class DriverMapRound23Test {
    private static final TeleOpConfig CFG = new TeleOpConfig();
    private static final double FREE = LR1Config.freeTicksPerS(LR1Config.ROLLERS);

    /** #1: RT run tapers, gentle run does not: save -> load -> validate -> calibrated (the old file became unreadable) */
    @Test
    public void aTaperedRtRunStillSavesAReadableCalibration() throws Exception {
        DriverMapHarness s = new DriverMapHarness(FieldConstants.Alliance.RED, true, false);
        s.sim.rollerSpinAmpsPerPower = 11.5;                 // gentle ~2.8 A read, RT ~3.7 A: the guard tapers RT
        RollerCalibration c = s.calibrate();
        assertTrue("RT tapered", c.get(0.4).tapered);
        assertFalse("gentle did not", c.get(0.3).tapered);
        assertTrue(Double.isFinite(c.get(0.4).peakA));
        File f = new File("build", "roller_cal_rt_taper_test.json");
        try {
            c.save(f, x -> DriverMapLogic.validateCalibration(x, s.cfg), DriverMapRound21Test.POSIX);
            RollerCalibration back = RollerCalibration.load(f);
            assertNull(DriverMapLogic.validateCalibration(back, s.cfg));
            s.logic.setRollerCalibration(back);
            assertTrue(s.logic.rollersCalibrated());
        } finally {
            assertTrue(!f.exists() || f.delete());
        }
    }

    /** #1: the save backstop - a calibration the validator refuses never replaces the old file */
    @Test
    public void aRefusedCalibrationIsNeverWritten() throws Exception {
        File f = new File("build", "roller_cal_backstop_test.json");
        RollerCalibration good = new RollerCalibration(1, Arrays.asList(
                new RollerCalibration.Entry(0.3, 0.5, 0.87 * 0.3 * FREE, 2.5, 0.05, 0.003, 2.5, false),
                new RollerCalibration.Entry(0.4, 0.6, 0.87 * 0.4 * FREE, 3.3, 0.05, 0.003, 3.7, true)));
        RollerCalibration bad = new RollerCalibration(2, Arrays.asList(
                new RollerCalibration.Entry(0.3, 0.5, 0.87 * 0.3 * FREE, 2.5, 0.05, 0.003, 2.5, true),
                new RollerCalibration.Entry(0.4, 0.6, 0.87 * 0.4 * FREE, 3.3, 0.05, 0.003, 3.7, true)));
        try {
            good.save(f, x -> DriverMapLogic.validateCalibration(x, CFG), DriverMapRound21Test.POSIX);
            try {
                bad.save(f, x -> DriverMapLogic.validateCalibration(x, CFG), DriverMapRound21Test.POSIX);
                fail("a gentle-pull taper must not be saved");
            } catch (java.io.IOException expected) {
                assertTrue(expected.getMessage(), expected.getMessage().contains("NOT SAVED"));
            }
            assertEquals(1, RollerCalibration.load(f).timestampMs);
        } finally {
            assertTrue(!f.exists() || f.delete());
        }
    }

    private static TeleOpLogic.Inputs sample(double t, double applied, double power, double cmd, double segT0,
                                             double amps, double vel, double loopVel, boolean taper) {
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
        in.rollerTaper = taper;
        return in;
    }

    private static DriverMapLogic calibrated() {
        DriverMapLogic m = new DriverMapLogic(FieldConstants.Alliance.RED, CFG, ShotTable.lr1());
        m.setRollerCalibration(new RollerCalibration(1, Arrays.asList(
                new RollerCalibration.Entry(0.3, 0.5, 0.87 * 0.3 * FREE, 2.5, 0.05, 0.003, 2.5, false),
                new RollerCalibration.Entry(0.4, 0.6, 0.87 * 0.4 * FREE, 3.3, 0.05, 0.003, 2.9, false))));
        return m;
    }

    /** #2: LT -> gentle pull: the plugging taper is ignored, but once turning forward a taper (a ball) is a grip */
    @Test
    public void theReverseExemptionEndsOnceTurningForward() {
        DriverMapLogic m = calibrated();
        double vf = 0.87 * 0.3 * FREE, t = 1;
        m.update(sample(t, 0, 0, 0, Double.NaN, Double.NaN, 0, 0, false));
        for (int i = 0; i < 10; i++) {                       // LT: turning out
            m.update(sample(t += 0.02, -0.8, -0.8, -0.8, 1.0, 1.5, -1800, -1800, false));
        }
        double seg = t;
        int before = m.gripEdges();
        m.update(sample(t += 0.02, 0.3, -0.8, -0.8, 1.0, 1.5, -1800, -1500, false));   // gentle pull starts
        m.update(sample(t += 0.02, 0.3, 0.3, 0.3, seg, 3.6, -900, -600, true));      // plugging: tapered, reverse
        m.update(sample(t += 0.02, 0.3, 0.3, 0.3, seg, 2.5, 150, 300, true));        // first forward: still transient
        assertEquals("the plugging transient is ignored", before, m.gripEdges());
        for (int i = 0; i < 6; i++) {                        // running forward, free
            m.update(sample(t += 0.02, 0.3, 0.3, 0.3, seg, 0.5, vf, vf, false));
        }
        m.update(sample(t += 0.02, 0.28, 0.3, 0.3, seg, 0.5, vf, vf, true));         // a ball: the guard tapers
        assertTrue("taper while turning forward = a grip", m.gripEdges() > before);
    }

    /** #3: a stamped reading whose speed was not acquired with it (NaN) is not judged with the loop-start speed */
    @Test
    public void aReadingWithoutItsOwnSpeedIsNotJudged() {
        DriverMapLogic m = calibrated();
        double t = 1;
        m.update(sample(t, 0, 0, 0, Double.NaN, Double.NaN, 0, 0, false));
        m.update(sample(t += 0.02, 0.3, 0, 0.3, Double.NaN, Double.NaN, Double.NaN, 0, false));
        int before = m.gripEdges();
        // spin-up current read late (2.2 A, rotor at 35 %), the loop-start speed cached early (~5 %): skewed pair
        m.update(sample(t += 0.05, 0.3, 0.3, 0.3, t - 0.05, 2.2, Double.NaN, 40, false));
        m.update(sample(t += 0.05, 0.3, 0.3, 0.3, t - 0.1, 1.2, Double.NaN, 300, false));
        assertEquals(before, m.gripEdges());
    }

    /** #4: RB held through an LT tap: the reverse coast earns no inward dwell; no STACK EMPTY while a ball is gripped */
    @Test
    public void aReverseCoastEarnsNoDwell() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        assertTrue(s.aimAndOpen(6));
        s.in.rb = true;
        s.in.lt = 1;
        s.run(0.4);                                          // turning out fast
        s.in.lt = 0;
        double dwell0 = s.logic.rollerDwellS();
        boolean[] badDwell = {false};
        for (int i = 0; i < 30 && s.sim.rollerVel < 0; i++) {
            s.step();
            badDwell[0] |= s.logic.rollerDwellS() > dwell0 + 1e-9 && s.in.rollerVel < 0;
        }
        assertFalse("dwell earned while turning out", badDwell[0]);
        s.in.rb = false;
        s.tap("b");
        s.run(1);

        // after the LT release the gentle pull still runs its full dwell turning IN, so a ball arriving then is pulled in
        DriverMapHarness g = new DriverMapHarness();
        g.shootEmpty();
        assertTrue(g.aimAndOpen(6));
        g.in.rb = true;
        g.in.lt = 1;
        g.run(0.4);
        g.in.lt = 0;
        double freeIn = 0.5 * g.cfg.feedRollerPower * LR1Config.freeTicksPerS(LR1Config.ROLLERS);
        double inS = 0;
        boolean ballPlaced = false;
        for (int i = 0; i < 100; i++) {
            g.step();
            if (g.in.rollerApplied > 0 && g.in.rollerVel >= freeIn) {
                inS += g.sim.dt;
                if (!ballPlaced) {
                    g.sim.mouth.add(g.sim.t + 0.1);          // a ball 0.1 s after the rollers turn in again
                    ballPlaced = true;
                }
            }
        }
        assertTrue("turning-in time after the release " + inS, inS >= g.cfg.gripToNipS - 0.021);
        assertTrue("the ball was pulled in", g.sim.mouth.isEmpty());
        assertTrue(g.logic.stackMaybeLoaded());
    }
}
