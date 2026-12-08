package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

import org.junit.Test;

public class MotorGuardTest {
    /** with SOFTWARE_PLAN's default 0.30 the stall rule never saw the indexer's 0.19 / 0.20 operating powers */
    @Test
    public void indexerStallRuleWatchesTheOperatingPowers() {
        for (double p : new double[]{LR1Config.INDEX_LOAD_POWER,
                -LR1Config.INDEXER_BACKOFF_POWER}) {
            MotorGuard g = new MotorGuard();
            g.stallPower = LR1Config.INDEXER_STALL_POWER;
            double t = 0;
            while (t < 1 && g.state() != MotorGuard.State.OFF_RETRY) {
                g.update(t, p, Double.NaN, 0);
                t += 0.02;
            }
            assertEquals("power " + p, MotorGuard.State.OFF_RETRY, g.state());
        }
    }

    @Test
    public void tapersAboveThreeAndAHalfAmps() {
        MotorGuard g = new MotorGuard();
        assertEquals(1.0, g.update(0, 1.0, 3.0, 500), 1e-9);
        assertEquals(0.75, g.update(0.02, 1.0, 3.75, 500), 1e-9);
        assertEquals(MotorGuard.State.TAPER, g.state());
        assertEquals(0.5, g.update(0.04, 1.0, 3.99, 500), 0.02);
    }

    @Test
    public void overcurrentCutsOffRetriesOnceThenJams() {
        MotorGuard g = new MotorGuard();
        double t = 0;
        for (; t < 0.29; t += 0.02) {
            g.update(t, 1.0, 4.5, 500);
        }
        assertEquals(0.0, g.update(0.32, 1.0, 4.5, 500), 1e-9);
        assertEquals(MotorGuard.State.OFF_RETRY, g.state());
        assertEquals(0.0, g.update(0.6, 1.0, 1.0, 500), 1e-9);
        assertEquals(1.0, g.update(0.85, 1.0, 1.0, 500), 1e-9);    // retry after 0.5 s off
        for (t = 0.9; t < 1.3; t += 0.02) {
            g.update(t, 1.0, 4.5, 500);
        }
        assertEquals(MotorGuard.State.JAM, g.state());
        assertEquals(0.0, g.update(2.0, 1.0, 0.5, 500), 1e-9);
        g.reset();
        assertEquals(1.0, g.update(2.1, 1.0, 0.5, 500), 1e-9);
    }

    @Test
    public void stallTripsOnlyAboveStallPower() {
        MotorGuard g = new MotorGuard();
        for (double t = 0; t < 1.0; t += 0.02) {
            g.update(t, 0.19, Double.NaN, 0);                       // LOAD power holding on the kicker: no trip
        }
        assertEquals(MotorGuard.State.OK, g.state());
        for (double t = 1.0; t < 1.4; t += 0.02) {
            g.update(t, 0.6, Double.NaN, 5);
        }
        assertEquals(MotorGuard.State.OFF_RETRY, g.state());
        assertEquals("stall", g.lastReason());
    }

    @Test
    public void retryCounterClearsAfterNormalRunning() {
        MotorGuard g = new MotorGuard();
        for (double t = 0; t < 0.4; t += 0.02) {
            g.update(t, 1.0, 4.5, 500);
        }
        for (double t = 0.4; t < 5.0; t += 0.02) {
            g.update(t, 1.0, 1.0, 500);
        }
        for (double t = 5.0; t < 5.4; t += 0.02) {
            g.update(t, 1.0, 4.5, 500);
        }
        assertEquals(MotorGuard.State.OFF_RETRY, g.state());
    }

    @Test
    public void clearingFaultsNeverCancelsARetryPauseOrTheTripCount() {
        MotorGuard g = new MotorGuard();
        double t = 0;
        while (g.state() != MotorGuard.State.OFF_RETRY) {     // a stalled roller: first trip
            g.update(t, 0.8, Double.NaN, 0);
            t += 0.02;
        }
        org.junit.Assert.assertFalse("no JAM latched: nothing to clear", g.clearJam());
        org.junit.Assert.assertEquals("the retry pause stays", 0, g.update(t, 0.8, Double.NaN, 0), 0);
        org.junit.Assert.assertEquals(MotorGuard.State.OFF_RETRY, g.state());
        for (int i = 0; i < 200 && g.state() != MotorGuard.State.JAM; i++) {
            g.clearJam();                                    // Y tapped every loop
            g.update(t, 0.8, Double.NaN, 0);
            t += 0.02;
        }
        org.junit.Assert.assertEquals("the trip count stays: it latches", MotorGuard.State.JAM, g.state());
        org.junit.Assert.assertEquals(2, g.totalTrips());
        org.junit.Assert.assertTrue(g.clearJam());
        org.junit.Assert.assertEquals(MotorGuard.State.OK, g.state());
    }
}
