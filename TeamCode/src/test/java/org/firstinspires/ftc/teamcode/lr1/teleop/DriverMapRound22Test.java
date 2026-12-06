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
 * review round 22: the taper rule on the reading's own commanded / applied power (never on a spin-up from a reverse);
 * the calibration's peak = the highest current READ (a tapered run refused); a guard retry starts a new segment; no
 * delete in the save fallback; strict JSON numbers
 */
public class DriverMapRound22Test {
    private static final TeleOpConfig CFG = new TeleOpConfig();
    private static final double FREE = LR1Config.freeTicksPerS(LR1Config.ROLLERS);

    private static TeleOpLogic.Inputs sample(double t, double applied, double power, double cmd, double segT0,
                                             double amps, double vel, boolean taper) {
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

    /** #1: RB held on an empty robot, an LT tap, then the gentle pull resumes: no grip, still "empty" */
    @Test
    public void anLtTapDuringTheGentlePullIsNoGrip() {
        for (double tapAt : new double[]{0.05, 0.1, 0.15}) {
            DriverMapHarness s = new DriverMapHarness();
            s.shootEmpty();
            assertTrue(s.aimAndOpen(6));
            assertFalse(s.logic.stackMaybeLoaded());
            int before = s.logic.gripEdges();
            boolean[] tapered = {false};
            s.extra = i -> tapered[0] |= i.rollerTaper;
            s.in.rb = true;
            s.run(tapAt);
            s.in.lt = 1;
            s.run(0.15);
            s.in.lt = 0;
            s.run(0.6);
            s.in.rb = false;
            s.run(0.4);
            assertEquals("LT at " + tapAt + " (tapered " + tapered[0] + ")", before, s.logic.gripEdges());
            assertFalse("LT at " + tapAt, s.logic.stackMaybeLoaded());
        }
    }

    /** #1: a taper paired with an eject / off / reverse-turning reading is no grip; with a forward gentle one it is */
    @Test
    public void theTaperIsJudgedOnItsOwnReading() {
        double vf = 0.87 * 0.3 * FREE;
        // {applied, sample power, commanded, speed}
        double[][] noGrip = {{-0.8, -0.8, -0.8, -900}, {0, 0.3, 0.3, -300}, {0.3, 0.3, 0.3, -300}, {0, 0, 0, 0}};
        for (double[] k : noGrip) {
            DriverMapLogic m = calibrated();
            double t = 1;
            m.update(sample(t, 0, 0, 0, Double.NaN, Double.NaN, 0, false));
            for (int i = 0; i < 25; i++) {
                m.update(sample(t += 0.02, 0.3, 0.3, 0.3, 1.0, 0.5, vf, false));
            }
            int before = m.gripEdges();
            m.update(sample(t += 0.02, k[0], k[1], k[2], t - 0.04, 0.5, k[3], true));
            assertEquals(Arrays.toString(k), before, m.gripEdges());
        }
        DriverMapLogic m = calibrated();
        double t = 1;
        m.update(sample(t, 0, 0, 0, Double.NaN, Double.NaN, 0, false));
        for (int i = 0; i < 25; i++) {
            m.update(sample(t += 0.02, 0.3, 0.3, 0.3, 1.0, 0.5, vf, false));
        }
        int before = m.gripEdges();
        m.update(sample(t += 0.02, 0.28, 0.3, 0.3, 1.0, 0.5, vf, true));         // forward gentle pull, tapered
        assertTrue(m.gripEdges() > before);
    }

    /** #2: noisy rollers whose real read peak is ~3.0 A calibrate (the old amps + spinK extrapolation refused them) */
    @Test
    public void aHealthyHighPeakCalibrationIsAccepted() {
        for (long seed = 1; seed <= 5; seed++) {
            DriverMapHarness s = new DriverMapHarness();
            s.sim.rng.setSeed(seed);
            s.sim.rollerSpinAmpsPerPower = 12.0;             // ~2.9-3.1 A read at the first reading at 0.3
            RollerCalibration c = s.calibrate();
            RollerCalibration.Entry e = c.get(0.3);
            assertTrue("seed " + seed + " peak " + e.peakA, e.peakA > 2.8 && e.peakA <= 3.2);
            assertTrue("the extrapolation would be > 3.2: " + (e.amps + e.spinK), e.amps + e.spinK > 3.2);
            assertNull("seed " + seed, DriverMapLogic.validateCalibration(c, s.cfg));
        }
    }

    /** #2: a run that read 3.6 A (and so tapered) is refused */
    @Test
    public void aRunThatReadTooMuchIsRefused() {
        RollerCalibration.Run run = new RollerCalibration.Run(0.3);
        double vf = 0.87 * 0.3 * FREE;
        for (double t = 0.02; t <= 2.0; t += 0.02) {
            double d = Math.exp(-t / 0.05);
            run.add(t, t < 0.03 ? 3.6 : 0.5 + 2.5 * d, vf * (1 - d));
        }
        RollerCalibration.Entry e = run.result();
        assertEquals(3.6, e.peakA, 1e-9);
        RollerCalibration c = new RollerCalibration(1, Arrays.asList(e,
                new RollerCalibration.Entry(0.4, 0.6, 0.87 * 0.4 * FREE, 3.3, 0.05, 0.003, 2.9, false)));
        assertNotNull(DriverMapLogic.validateCalibration(c, CFG));

        DriverMapHarness s = new DriverMapHarness();
        s.sim.rollerSpinAmpsPerPower = 16.0;                 // the guard tapers in the run
        String why = DriverMapLogic.validateCalibration(s.calibrate(), s.cfg);
        assertNotNull(why);
        assertTrue(why, why.contains("TAPERED") || why.contains("taper"));
    }

    /** #3: a held gentle pull through a guard OFF / retry (a brief stall): the restart's spin-up is no grip */
    @Test
    public void aGuardRetryRestartIsNoGrip() {
        DriverMapHarness s = new DriverMapHarness();
        s.shootEmpty();
        assertTrue(s.aimAndOpen(6));
        int before = s.logic.gripEdges();
        boolean[] retried = {false};
        s.sim.rollerStallUntil = s.sim.t + 0.45;
        s.in.rb = true;
        for (int i = 0; i < 75; i++) {
            s.step();
            retried[0] |= s.sim.rollerGuard.state() == org.firstinspires.ftc.teamcode.lr1.logic.MotorGuard.State.OFF_RETRY;
        }
        s.in.rb = false;
        s.run(0.4);
        assertTrue("the guard went OFF and retried", retried[0]);
        assertEquals(before, s.logic.gripEdges());
        assertFalse(s.logic.stackMaybeLoaded());
    }

    /** #5: a failed rename keeps the old calibration and reports it; no temp file left */
    @Test
    public void aFailedRenameKeepsTheOldFile() throws Exception {
        File f = new File("build", "roller_cal_keep_test.json"), tmp = new File("build", "roller_cal_keep_test.json.tmp");
        RollerCalibration old = new RollerCalibration(111, Arrays.asList(
                new RollerCalibration.Entry(0.3, 0.5, 700, 2.5, 0.05, 0.003, 2.5, false)));
        RollerCalibration neu = new RollerCalibration(222, Arrays.asList(
                new RollerCalibration.Entry(0.3, 0.6, 700, 2.5, 0.05, 0.003, 2.5, false)));
        try {
            old.save(f, null, DriverMapRound21Test.POSIX);
            try {
                neu.save(f, null, (from, to) -> false);
                fail("a failed rename must fail the save");
            } catch (java.io.IOException expected) {
                assertTrue(expected.getMessage(), expected.getMessage().contains("NOT SAVED"));
            }
            assertEquals(111, RollerCalibration.load(f).timestampMs);
            assertFalse(tmp.exists());
        } finally {
            assertTrue(!f.exists() || f.delete());
            assertTrue(!tmp.exists() || tmp.delete());
        }
    }

    /** #6: JSON number syntax and finite values in every field */
    @Test
    public void numbersAreStrictAndFinite() {
        String good = new RollerCalibration(5, Arrays.asList(
                new RollerCalibration.Entry(0.3, 0.5, 700, 2.5, 0.05, 0.003, 2.5, false))).toJson();
        assertEquals(5, RollerCalibration.parse(good).timestampMs);
        String[] fields = {"timestampMs", "power", "amps", "vel", "spinK", "tauS", "deadS", "peakA", "tapered"};
        String[] bad = {"+1", "01", "1.", ".5", "1e999", "-1e999", "NaN", "Infinity", "1e", "--1", "0x10"};
        for (String field : fields) {
            for (String b : bad) {
                String json = good.replaceFirst("\"" + field + "\": [^,}]+", "\"" + field + "\": " + b);
                try {
                    RollerCalibration.parse(json);
                    fail(field + " = " + b + " accepted");
                } catch (IllegalArgumentException expected) {
                    // refused
                }
            }
        }
    }
}
