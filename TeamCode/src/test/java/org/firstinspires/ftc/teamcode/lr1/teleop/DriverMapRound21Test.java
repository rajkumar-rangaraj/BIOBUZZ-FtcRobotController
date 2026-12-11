package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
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
 * review round 21: readings keyed by the COMMANDED power + a guard taper during a gentle pull = a grip; readings timed
 * by when they were READ (dead time from the calibration); a reversed encoder refused; the last inward sample judged
 * at an intake -> eject switch; atomic save, strict parser, both powers required
 */
public class DriverMapRound21Test {
    private static final TeleOpConfig CFG = new TeleOpConfig();
    private static final double FREE = LR1Config.freeTicksPerS(LR1Config.ROLLERS);
    /** rename(2) as on the hub (replaces the target); the Windows test host's File.renameTo does not */
    static final RollerCalibration.Renamer POSIX = (from, to) -> (!to.exists() || to.delete()) && from.renameTo(to);

    private static RollerCalibration.Entry entry(double p, double amps, double spinK) {
        return new RollerCalibration.Entry(p, amps, 0.87 * p * FREE, spinK, 0.05, 0.003, 2.5, false);
    }

    private static RollerCalibration cal(double spinKFeed) {
        return new RollerCalibration(1, Arrays.asList(entry(0.3, 0.5, spinKFeed), entry(0.4, 0.6, 3.3)));
    }

    /** a stamped reading: read at t, under applied power, commanded cmd that went on at segT0 */
    private static TeleOpLogic.Inputs sample(double t, double applied, double power, double cmd, double segT0,
                                             double amps, double vel) {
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
        in.rollerVel = vel;
        return in;
    }

    private static DriverMapLogic calibrated() {
        DriverMapLogic m = new DriverMapLogic(FieldConstants.Alliance.RED, CFG, ShotTable.lr1());
        m.setRollerCalibration(cal(2.5));
        return m;
    }

    /** #1a: a tapered reading (applied 0.27 of a commanded 0.3) is judged against the 0.3 level: no new segment */
    @Test
    public void aTaperedReadingIsJudgedAtTheCommandedPower() {
        DriverMapLogic m = calibrated();
        double vf = 0.87 * 0.3 * FREE, t = 1;
        m.update(sample(t, 0, 0, 0, Double.NaN, Double.NaN, 0));
        for (int i = 0; i < 25; i++) {
            m.update(sample(t += 0.02, 0.3, 0.3, 0.3, 1.0, 0.5, vf));
        }
        int before = m.gripEdges();
        for (int i = 0; i < 3; i++) {
            m.update(sample(t += 0.02, 0.27, 0.27, 0.3, 1.0, 0.5 + 0.6, vf));   // guard-tapered, + a grip's current
        }
        assertTrue("grip seen (" + before + " -> " + m.gripEdges() + ")", m.gripEdges() > before);
    }

    /** #1b: tau 0.5, a ball at the mouth when the gentle pull starts, the guard tapers: a grip, "maybe loaded" */
    @Test
    public void aTaperDuringTheGentlePullIsAGrip() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.rollerSpinTauS = 0.5;
        s.recalibrate();
        s.shootEmpty();
        assertTrue(s.aimAndOpen(6));
        int before = s.logic.gripEdges();
        boolean[] tapered = {false};
        s.extra = i -> tapered[0] |= i.rollerTaper;
        s.sim.mouth.add(s.sim.t);
        s.in.rb = true;
        s.run(0.6);
        s.in.rb = false;
        s.run(0.3);
        assertTrue("the guard tapered", tapered[0]);
        assertTrue(s.logic.gripEdges() > before);
        assertTrue(s.logic.stackMaybeLoaded());
    }

    /** #1 (round 22: the peak actually READ): within 0.3 A of the 3.5 A taper, or a tapered run, is refused */
    @Test
    public void aSpinUpPeakNearTheTaperIsRefused() {
        assertNull(DriverMapLogic.validateCalibration(cal(2.5), CFG));            // 2.5 A read
        for (double[] k : new double[][]{{3.3, 0}, {2.5, 1}}) {                   // {peak read, tapered}
            RollerCalibration c = new RollerCalibration(1, Arrays.asList(new RollerCalibration.Entry(0.3, 0.5,
                    0.87 * 0.3 * FREE, 2.5, 0.05, 0.003, k[0], k[1] == 1), entry(0.4, 0.6, 3.3)));
            String why = DriverMapLogic.validateCalibration(c, CFG);
            assertNotNull(why);
            assertTrue(why, why.toLowerCase(java.util.Locale.US).contains("taper"));
        }
    }

    /** the false "maybe loaded" rate of short empty taps */
    private static double falseMaybeRate(double dt, int lag) {
        int maybe = 0, n = 0;
        for (long seed = 1; seed <= 5; seed++) {
            DriverMapHarness s = new DriverMapHarness();
            s.sim.dt = dt;
            s.sim.rollerReadLagLoops = lag;
            s.sim.rng.setSeed(seed);
            s.recalibrate();
            s.shootEmpty();
            assertTrue(s.aimAndOpen(6));
            for (int loops : new int[]{1, 2, 3, 5}) {
                // 11 Dec: every tap on an OPEN gate (an RB press on a CLOSED gate stores while the volley waits - a
                // real "maybe loaded"; the faster close with the 45 t/s still test made tap 3 land after the settle)
                if (s.logic.gate() != DriverMapLogic.Gate.OPEN) {
                    assertTrue(s.aimAndOpen(6));
                }
                s.in.rb = true;
                for (int k = 0; k < loops; k++) {
                    s.step();
                }
                s.in.rb = false;
                s.run(0.5);
                n++;
                if (s.logic.stackMaybeLoaded()) {
                    maybe++;
                    s.shootEmpty();
                    assertTrue(s.aimAndOpen(6));
                }
            }
        }
        return maybe / (double) n;
    }

    /** #2: readings 3-4 loops late at a 20 / 50 ms loop: short empty taps rarely give "maybe loaded" (<= 5 %) */
    @Test
    public void lateReadingsGiveFewFalseMaybes() {
        for (double dt : new double[]{0.02, 0.05}) {
            for (int lag : new int[]{3, 4}) {
                double rate = falseMaybeRate(dt, lag);
                assertTrue("dt " + dt + " lag " + lag + ": " + rate, rate <= 0.05);
            }
        }
    }

    /** #2: a 100 ms loop gap during an empty spin-up: no grip */
    @Test
    public void aLoopGapDuringTheSpinUpIsNoGrip() {
        for (int gapAt = 1; gapAt <= 4; gapAt++) {
            DriverMapHarness s = new DriverMapHarness();
            s.shootEmpty();
            assertTrue(s.aimAndOpen(6));
            int before = s.logic.gripEdges();
            s.in.rb = true;
            for (int k = 0; k < 15; k++) {
                s.sim.dt = k == gapAt ? 0.1 : 0.02;
                s.step();
            }
            s.sim.dt = 0.02;
            s.in.rb = false;
            s.run(0.5);
            assertEquals("gap at loop " + gapAt, before, s.logic.gripEdges());
            assertFalse("gap at loop " + gapAt, s.logic.stackMaybeLoaded());
        }
    }

    /** #3: a reversed roller encoder (negative speed with positive power) is refused with a clear message */
    @Test
    public void aReversedEncoderIsRefused() {
        DriverMapHarness s = new DriverMapHarness();
        s.calibrationVelSign = -1;
        RollerCalibration c = s.calibrate();
        assertTrue(c.get(0.3).vel < 0);
        String why = DriverMapLogic.validateCalibration(c, s.cfg);
        assertNotNull(why);
        assertTrue(why, why.contains("NEGATIVE"));
    }

    /** #4: an inward reading (grip) that arrives when the output is already reversed is judged; eject current is not */
    @Test
    public void theLastInwardSampleIsJudgedAtAnEjectSwitch() {
        DriverMapLogic m = calibrated();
        double vf = 0.87 * 0.3 * FREE, t = 1;
        m.update(sample(t, 0, 0, 0, Double.NaN, Double.NaN, 0));
        for (int i = 0; i < 25; i++) {
            m.update(sample(t += 0.02, 0.3, 0.3, 0.3, 1.0, 0.5, vf));
        }
        int before = m.gripEdges();
        // output already reversed (LT); this reading was taken while still pulling in: + 0.6 A, 10 % slower
        m.update(sample(t += 0.02, -0.8, 0.3, 0.3, 1.0, 1.1, 0.9 * vf));
        m.update(sample(t += 0.02, -0.8, -0.8, -0.8, t - 0.04, 1.5, -200));
        m.update(sample(t += 0.02, -0.8, -0.8, -0.8, t - 0.06, 1.5, -900));
        assertTrue("inward grip at the switch counted", m.gripEdges() > before);

        DriverMapLogic e = calibrated();
        t = 1;
        e.update(sample(t, 0, 0, 0, Double.NaN, Double.NaN, 0));
        for (int i = 0; i < 25; i++) {
            e.update(sample(t += 0.02, 0.3, 0.3, 0.3, 1.0, 0.5, vf));
        }
        before = e.gripEdges();
        e.update(sample(t += 0.02, -0.8, 0.3, 0.3, 1.0, 0.5, vf));                // a clean last inward reading
        for (int i = 0; i < 5; i++) {
            e.update(sample(t += 0.02, -0.8, -0.8, -0.8, t - 0.04, 1.5, -900));   // eject current alone
        }
        assertEquals("eject current is no grip", before, e.gripEdges());
    }

    /** #5: a truncated file and a file without the RT power are refused; a save replaces the old file atomically */
    @Test
    public void truncatedOrIncompleteCalibrationsAreRefused() throws Exception {
        String json = cal(2.5).toJson();
        for (int cut : new int[]{json.length() - 1, json.length() - 3, json.indexOf("}, {") + 1, json.length() / 2}) {
            try {
                RollerCalibration.parse(json.substring(0, cut));
                fail("accepted a file cut at " + cut);
            } catch (IllegalArgumentException expected) {
                // refused
            }
        }
        RollerCalibration feedOnly = new RollerCalibration(1, Arrays.asList(entry(0.3, 0.5, 2.5)));
        String why = DriverMapLogic.validateCalibration(RollerCalibration.parse(feedOnly.toJson()), CFG);
        assertNotNull(why);
        assertTrue(why, why.contains("0.40"));

        File f = new File("build", "roller_cal_atomic_test.json");
        File tmp = new File("build", "roller_cal_atomic_test.json.tmp");
        try {
            feedOnly.save(f, null, POSIX);
            cal(2.5).save(f, null, POSIX);                                             // over the old one
            assertEquals(2, RollerCalibration.load(f).entries().size());
            assertFalse("no temp file left", tmp.exists());
        } finally {
            assertTrue(!f.exists() || f.delete());
            assertTrue(!tmp.exists() || tmp.delete());
        }
    }
}
