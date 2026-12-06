package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration;
import org.junit.Test;

import java.io.File;
import java.util.Arrays;

/**
 * review round 20: the KNOWN-CLEAR pit calibration ("LR1 Roller Calibrate (rollers EMPTY)") is the only roller
 * reference; time-based startup allowance with the spin-up deficit capped by the calibrated curve; delayed readings
 * watched and the LAST powered one judged; spin-up compensation kept while below the free speed; no learning pull
 */
public class DriverMapRound20Test {
    private static final TeleOpConfig CFG = new TeleOpConfig();
    private static final double FREE = LR1Config.freeTicksPerS(LR1Config.ROLLERS);

    private static RollerCalibration.Entry entry(double p, double amps, double velFrac, double spinK, double tau) {
        return new RollerCalibration.Entry(p, amps, velFrac * p * FREE, spinK, tau, 0, 2.5, false);
    }

    /** #1: JSON round trip, garbage refused, the bench anchors and a missing gentle-pull power refused */
    @Test
    public void calibrationFileParsesAndValidates() throws Exception {
        RollerCalibration c = new RollerCalibration(1234L, Arrays.asList(entry(0.3, 0.5, 0.87, 2.5, 0.05),
                entry(0.4, 0.6, 0.87, 3.3, 0.05)));
        RollerCalibration back = RollerCalibration.parse(c.toJson());
        assertEquals(1234L, back.timestampMs);
        assertEquals(0.6, back.get(0.4).amps, 1e-4);
        assertEquals(3.3, back.get(0.4).spinK, 1e-4);
        assertNull(DriverMapLogic.validateCalibration(back, CFG));

        File f = new File("build", "roller_cal_test.json");      // the module's build folder
        try {
            c.save(f, null);
            assertEquals(0.5, RollerCalibration.load(f).get(0.3).amps, 1e-4);
        } finally {
            assertTrue(!f.exists() || f.delete());
        }
        assertNull(RollerCalibration.load(new File("build", "no_such_roller_cal.json")));
        for (String bad : new String[]{"", "{}", "{\"entries\": []}", "{\"entries\": [{\"power\": 0.3}]}"}) {
            try {
                RollerCalibration.parse(bad);
                fail(bad);
            } catch (IllegalArgumentException expected) {
                // refused
            }
        }
        assertNotNull("too much current", DriverMapLogic.validateCalibration(new RollerCalibration(0,
                Arrays.asList(entry(0.3, 1.1, 0.87, 2.5, 0.05))), CFG));
        assertNotNull("too slow", DriverMapLogic.validateCalibration(new RollerCalibration(0,
                Arrays.asList(entry(0.3, 0.5, 0.5, 2.5, 0.05))), CFG));
        assertNotNull("no spin-up", DriverMapLogic.validateCalibration(new RollerCalibration(0,
                Arrays.asList(entry(0.3, 0.5, 0.87, Double.NaN, 0.05))), CFG));
        assertNotNull("no gentle-pull power", DriverMapLogic.validateCalibration(new RollerCalibration(0,
                Arrays.asList(entry(0.4, 0.6, 0.87, 3.3, 0.05))), CFG));
    }

    /** #1: the measuring run on an ideal motor gives its free level, tau and spin-up current */
    @Test
    public void aMeasuringRunFindsLevelTauAndSpinUp() {
        RollerCalibration.Run run = new RollerCalibration.Run(0.3);
        double vf = 700, tau = 0.1, k = 2.5;
        for (double t = 0.02; t <= 2.0; t += 0.02) {
            double d = Math.exp(-t / tau);
            run.add(t, 0.5 + k * d, vf * (1 - d));
        }
        RollerCalibration.Entry e = run.result();
        assertEquals(0.5, e.amps, 1e-3);
        assertEquals(vf, e.vel, 1);
        assertEquals(tau, e.tauS, 0.01);
        assertEquals(k, e.spinK, 0.05);
    }

    /** #1: a steady drag within the bench anchor during play never becomes the reference (calibrated or not) */
    @Test
    public void aDragDuringPlayIsNeverTheReference() {
        DriverMapHarness s = new DriverMapHarness();
        double cal = s.logic.rollerLevelAmps(0.3);
        s.sim.rollerFreeAmpsExtra = 0.3;                         // 0.8 A < the 0.9 A anchor
        for (int k = 0; k < 4; k++) {
            s.preload(2);
            assertTrue(s.aimAndOpen(6));
            s.in.rb = true;
            s.runUntil(6, () -> s.logic.gate() != DriverMapLogic.Gate.OPEN);
            s.in.rb = false;
            s.tap("b");
            s.run(1);
        }
        assertTrue(s.logic.rollerLevelAmps(0.3) <= cal + s.logic.calDriftA + 1e-9);

        DriverMapHarness u = new DriverMapHarness(FieldConstants.Alliance.RED, true, false);
        u.sim.rollerFreeAmpsExtra = 0.3;
        for (int k = 0; k < 3; k++) {
            u.preload(2);
            assertTrue(u.aimAndOpen(6));
            u.in.rb = true;
            u.runUntil(6, () -> u.logic.gate() != DriverMapLogic.Gate.OPEN);
            u.in.rb = false;
            u.tap("b");
            u.run(1);
        }
        assertFalse(u.logic.rollersCalibrated());
        assertTrue(u.logic.stackMaybeLoaded());
    }

    /** #2: 50 ms loop, calibrated: a ball at the mouth when the pull starts is seen */
    @Test
    public void aBallAtThePullStartIsSeenAt50ms() {
        for (long seed = 1; seed <= 6; seed++) {
            DriverMapHarness s = new DriverMapHarness();
            s.sim.dt = 0.05;
            s.sim.rng.setSeed(seed);
            s.recalibrate();
            s.shootEmpty();
            assertTrue(s.aimAndOpen(6));
            int before = s.logic.gripEdges();
            s.sim.mouth.add(s.sim.t);
            s.in.rb = true;
            s.run(0.4);
            assertTrue("seed " + seed, s.logic.gripEdges() > before);
            assertTrue("seed " + seed, s.logic.stackMaybeLoaded());
        }
    }

    /** #3: 50 ms loop, readings 4 loops late: a grip at the end of the pull is counted */
    @Test
    public void aGripAtThePullEndWithLateReadingsCounts() {
        for (double hold : new double[]{0.15, 0.2, 0.25}) {
            DriverMapHarness s = new DriverMapHarness();
            s.sim.dt = 0.05;
            s.sim.rollerReadLagLoops = 4;
            s.recalibrate();
            s.shootEmpty();
            assertTrue(s.aimAndOpen(6));
            assertFalse(s.logic.stackMaybeLoaded());
            s.sim.mouth.add(s.sim.t + hold - 0.05);
            s.in.rb = true;
            s.run(hold);
            s.in.rb = false;
            s.run(0.6);
            if (s.sim.mouth.isEmpty()) {
                assertTrue("hold " + hold, s.logic.stackMaybeLoaded());
            }
        }
    }

    /** #4: no balls, slow spin-ups (tau 0.2 / 0.3), seeds 1..10 (incl. 7): not a single grip edge through a volley */
    @Test
    public void aSlowSpinUpGivesNoGrip() {
        int bad = 0;
        StringBuilder where = new StringBuilder();
        for (double tau : new double[]{0.2, 0.3}) {
            for (long seed = 1; seed <= 10; seed++) {
                DriverMapHarness s = new DriverMapHarness();
                s.sim.rng.setSeed(seed);
                s.sim.rollerSpinTauS = tau;
                s.recalibrate();
                s.sim.balls.clear();
                int before = s.logic.gripEdges();
                assertTrue(s.aimAndOpen(6));
                s.in.rb = true;
                assertTrue(s.runUntil(8, () -> s.logic.gate() != DriverMapLogic.Gate.OPEN));
                s.in.rb = false;
                if (s.logic.gripEdges() != before || s.logic.stackMaybeLoaded()) {
                    bad++;
                    where.append(" tau ").append(tau).append(" seed ").append(seed);
                }
            }
        }
        assertEquals("false grips:" + where, 0, bad);
    }

    /** #5: calibrated at a 50 ms loop, played at 20 ms (and the other way): short empty taps stay "empty" */
    @Test
    public void aCadenceChangeKeepsShortTapsEmpty() {
        for (double[] dts : new double[][]{{0.05, 0.02}, {0.02, 0.05}}) {
            DriverMapHarness s = new DriverMapHarness();
            s.sim.dt = dts[0];
            s.recalibrate();
            s.sim.dt = dts[1];
            s.shootEmpty();
            assertTrue(s.aimAndOpen(6));
            for (double hold : new double[]{0.05, 0.1}) {
                s.in.rb = true;
                s.run(hold);
                s.in.rb = false;
                s.run(0.4);
                assertFalse(dts[0] + " -> " + dts[1] + " hold " + hold, s.logic.stackMaybeLoaded());
            }
        }
    }

    private static TeleOpLogic.Inputs sample(double t, double applied, double power, double amps, double vel) {
        TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
        in.t = t;
        in.hasRollers = true;
        in.rollerApplied = applied;
        in.rollerAmpsPower = power;
        in.rollerAmps = amps;
        in.rollerSampleVel = vel;
        in.rollerVel = vel;
        return in;
    }

    private static DriverMapLogic calibrated(double spinK) {
        DriverMapLogic m = new DriverMapLogic(FieldConstants.Alliance.RED, CFG,
                org.firstinspires.ftc.teamcode.lr1.logic.ShotTable.lr1());
        m.setRollerCalibration(new RollerCalibration(0, Arrays.asList(entry(0.3, 0.5, 0.87, spinK, 0.05))));
        return m;
    }

    /**
     * #2 (direct readings, 50 ms loop): a grip on the 2nd reading after power-on (0.10 s) is past the time-based
     * startup allowance (0.06 s): judged with a plain threshold, not "the first 3 readings" (= 0.15 s at 50 ms)
     */
    @Test
    public void theStartupAllowanceIsTimeBased() {
        DriverMapLogic m = calibrated(2.5);
        double vf = 0.87 * 0.3 * FREE, t = 1;
        m.update(sample(t, 0, 0, Double.NaN, 0));
        m.update(sample(t += 0.05, 0.3, 0, Double.NaN, 0));                 // power on, no paired reading yet
        double d1 = Math.exp(-1), d2 = Math.exp(-2);
        m.update(sample(t += 0.05, 0.3, 0.3, 0.5 + 2.5 * d1, vf * (1 - d1)));
        int before = m.gripEdges();
        m.update(sample(t += 0.05, 0.3, 0.3, 0.5 + 2.5 * d2 + 0.6, vf * (1 - d2)));   // + a grip
        assertTrue("grip at 0.10 s seen", m.gripEdges() > before);
    }

    /** #3 (direct readings, 50 ms loop, 4 loops late): the LAST powered reading after the stop is the one judged */
    @Test
    public void theLastLateReadingIsJudged() {
        DriverMapLogic m = calibrated(2.5);
        double vf = 0.87 * 0.3 * FREE, t = 1;
        m.update(sample(t, 0, 0, Double.NaN, 0));
        for (int i = 0; i < 20; i++) {
            m.update(sample(t += 0.05, 0.3, 0.3, 0.5, vf));                 // a steady clean pull
        }
        int before = m.gripEdges();
        for (int i = 0; i < 4; i++) {                                         // stopped; 4 late readings of the pull
            boolean last = i == 3;
            m.update(sample(t += 0.05, 0, 0.3, 0.5 + (last ? 0.6 : 0), vf * (last ? 0.9 : 1)));
        }
        m.update(sample(t += 0.05, 0, 0, 0, 0));
        m.update(sample(t += 0.05, 0, 0, Double.NaN, 0));
        assertTrue("grip in the last late reading", m.gripEdges() > before);
    }

    /** #5: a spin-up with no calibrated spin-up current is no grip evidence (unknown, not zero) */
    @Test
    public void anUnknownSpinUpIsNoEvidence() {
        DriverMapLogic m = calibrated(Double.NaN);
        double vf = 0.87 * 0.3 * FREE, t = 1;
        m.update(sample(t, 0, 0, Double.NaN, 0));
        m.update(sample(t += 0.05, 0.3, 0, Double.NaN, 0));
        for (int i = 1; i <= 3; i++) {
            double d = Math.exp(-i);
            m.update(sample(t += 0.05, 0.3, 0.3, 0.5 + 2.5 * d, vf * (1 - d)));
        }
        m.update(sample(t += 0.05, 0, 0.3, 0.5 + 2.5 * Math.exp(-4), vf * (1 - Math.exp(-4))));
        m.update(sample(t += 0.05, 0, 0, 0, 0));
        assertEquals(0, m.gripEdges());
    }
}
