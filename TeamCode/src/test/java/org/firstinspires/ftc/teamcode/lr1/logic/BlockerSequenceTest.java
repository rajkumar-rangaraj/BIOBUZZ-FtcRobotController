package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.BlockerSequence.IndexerCmd;
import org.firstinspires.ftc.teamcode.lr1.logic.BlockerSequence.State;
import org.junit.Test;

public class BlockerSequenceTest {
    private static final double DT = 0.02;

    /** small simulation: runs the sequence with a fixed environment until time tEnd */
    private static class Sim {
        final BlockerSequence b = new BlockerSequence();
        double t = 0;
        boolean ready = true, backOffDone = false, indexerStill = true;
        int balls = 4;
        /** kicker-RUNNING time from the previous ball (or the first kick) to each ball's dip; empty = blocker stuck */
        double[] dipAfterKick = {0.15, 0.25, 0.25, 0.25};
        double kickRun = 0;
        int nextBall = 0;
        boolean everKickWhileBlocked = false;

        void run(double tEnd) {
            while (t < tEnd) {
                boolean dip = false;
                if (b.kicker()) {
                    kickRun += DT;
                }
                if (b.kicker() && nextBall < dipAfterKick.length && kickRun >= dipAfterKick[nextBall] - 1e-9) {
                    dip = true;
                    nextBall++;
                    balls--;
                    kickRun = 0;
                }
                b.update(t, ready, dip, backOffDone, !b.kicker(), indexerStill, balls);
                if (b.kicker() && !b.retract()) {
                    everKickWhileBlocked = true;
                }
                t += DT;
            }
        }
    }

    @Test
    public void startsBlockedAndIdle() {
        Sim s = new Sim();
        s.run(1.0);
        assertEquals(State.BLOCKED, s.b.state());
        assertFalse(s.b.retract());
        assertFalse(s.b.kicker());
        assertEquals(IndexerCmd.HOLD, s.b.indexer());
    }

    @Test
    public void fullVolleyFollowsTheSequence() {
        Sim s = new Sim();
        s.run(0.1);
        s.b.request();
        s.run(0.12);
        assertEquals(State.BACK_OFF, s.b.state());
        assertEquals(IndexerCmd.BACK_OFF, s.b.indexer());
        assertFalse(s.b.retract());
        s.backOffDone = true;
        double retractAt = s.t;
        s.run(retractAt + 0.01);                        // one update: back-off done -> RETRACT now
        assertEquals(State.RETRACTING, s.b.state());
        assertTrue(s.b.retract());
        assertFalse(s.b.kicker());
        s.run(retractAt + 0.69);
        assertFalse("never kick before the 0.71 s dwell", s.b.kicker());
        s.run(retractAt + 0.76);
        assertEquals(State.FEEDING, s.b.state());
        assertTrue(s.b.kicker());
        assertEquals(IndexerCmd.FEED, s.b.indexer());
        s.run(retractAt + 3.0);
        assertEquals(4, s.b.shots());
        assertEquals(State.BLOCKED, s.b.state());
        assertFalse(s.b.retract());
        assertFalse(s.everKickWhileBlocked);
    }

    @Test
    public void waitsForShooterReady() {
        Sim s = new Sim();
        s.ready = false;
        s.backOffDone = true;
        s.b.request();
        s.run(2.0);
        assertEquals(State.RETRACTING, s.b.state());
        assertFalse(s.b.kicker());
        s.ready = true;
        s.run(2.1);
        assertEquals(State.FEEDING, s.b.state());
    }

    @Test
    public void backOffTimeoutFailsClosed() {
        Sim s = new Sim();
        s.b.request();
        s.run(0.45);
        assertEquals("loaded stack: still allowed to back off", State.BACK_OFF, s.b.state());
        s.run(0.6);                                      // the indexer never reports the back-off travel
        assertEquals(State.FAULT, s.b.state());
        assertFalse("never RETRACT without the back-off", s.b.retract());
        assertFalse(s.b.kicker());
        assertEquals(IndexerCmd.HOLD, s.b.indexer());
        assertTrue(s.b.fault().startsWith("BACK-OFF"));
    }

    @Test
    public void cancelDuringBackOffStaysBlocked() {
        Sim s = new Sim();
        s.b.request();
        s.run(0.1);
        s.b.cancel();
        boolean everRetracted = false;
        while (s.t < 1.0) {
            s.run(s.t + 0.01);
            everRetracted |= s.b.retract();
        }
        assertFalse(everRetracted);
        assertEquals(State.BLOCKED, s.b.state());
    }

    @Test
    public void noDipRetriesOnceThenStopsFeedAndClosesWhenStill() {
        Sim s = new Sim();
        s.dipAfterKick = new double[0];
        s.backOffDone = true;
        s.b.request();
        s.run(1.2);                                     // dwell 0.71 + 0.40 without a dip
        assertEquals(State.RETRACTING, s.b.state());   // retry: RETRACT again, dwell again
        assertFalse(s.b.kicker());
        s.indexerStill = false;                         // something still turns after the 2nd try
        s.run(2.4);
        assertEquals(State.FAULT_CLOSING, s.b.state());
        assertFalse("feed stops first", s.b.kicker());
        assertEquals(IndexerCmd.HOLD, s.b.indexer());
        assertTrue("never BLOCK on a moving ball", s.b.retract());
        assertTrue(s.b.fault().startsWith("BLOCKER?"));
        s.run(3.0);
        assertEquals(State.FAULT_CLOSING, s.b.state());
        s.indexerStill = true;
        s.run(3.25);
        assertEquals(State.FAULT_CLOSING, s.b.state());  // still for < 0.30 s
        s.run(3.4);
        assertEquals(State.FAULT, s.b.state());
        assertFalse("fault = BLOCK", s.b.retract());
        s.b.request();
        s.run(4.0);
        assertEquals(State.FAULT, s.b.state());        // stays until reset
        s.b.reset();
        assertEquals(State.BLOCKED, s.b.state());
    }

    @Test
    public void closesOnlyWhenEverythingIsStill() {
        Sim s = new Sim();
        s.b.closeCapS = 10;                             // the still rule alone (the 1 s cap: closingIsCappedAtOneSecond)
        s.backOffDone = true;
        s.dipAfterKick = new double[]{0.1};
        s.balls = 1;
        s.b.request();
        s.run(0.9);
        assertEquals(State.CLOSING, s.b.state());
        assertTrue("still RETRACTED while closing", s.b.retract());
        s.indexerStill = false;
        s.run(2.0);
        assertEquals(State.CLOSING, s.b.state());
        s.indexerStill = true;
        s.run(2.25);
        assertEquals(State.CLOSING, s.b.state());
        s.run(2.4);
        assertEquals(State.BLOCKED, s.b.state());
    }

    @Test
    public void cancelBeforeFeedingCloses() {
        Sim s = new Sim();
        s.backOffDone = true;
        s.b.request();
        s.run(0.3);
        s.b.cancel();
        s.run(1.0);
        assertEquals(State.BLOCKED, s.b.state());
        assertEquals(0, s.b.shots());
    }

    @Test
    public void readyLossStopsTheKickerAtOnceNoGrace() {
        Sim s = new Sim();
        s.backOffDone = true;
        s.dipAfterKick = new double[]{0.15};           // one ball out, then the flywheel sags
        s.b.request();
        s.run(1.0);
        assertTrue(s.b.kicker());
        s.ready = false;
        s.run(s.t + 0.01);                              // ONE loop
        assertEquals(State.FEEDING, s.b.state());
        assertFalse("not ready = no feed, no grace", s.b.kicker());
        assertEquals(IndexerCmd.HOLD, s.b.indexer());
        assertTrue("blocker stays RETRACTED", s.b.retract());
        s.run(3.0);                                     // paused time is not kicking time: the volley waits
        assertEquals(State.FEEDING, s.b.state());
        s.ready = true;
        s.run(s.t + 0.03);
        assertTrue("feeds again once ready", s.b.kicker());
    }

    @Test
    public void firstDipTimerCountsOnlyKickerRunningTime() {
        Sim s = new Sim();
        s.dipAfterKick = new double[0];
        s.backOffDone = true;
        s.b.request();
        s.run(0.85);                                    // FEEDING since ~0.72, kicked ~0.12 s
        assertEquals(State.FEEDING, s.b.state());
        s.ready = false;                                // feed paused for 2 s (e.g. aim / speed)
        s.run(2.85);
        assertEquals("paused time must not count toward BLOCKER?", State.FEEDING, s.b.state());
        assertTrue(s.b.fault().isEmpty());
        s.ready = true;
        s.run(3.0);
        assertEquals(State.FEEDING, s.b.state());
        s.run(3.2);                                     // 0.40 s of real kicking without a dip: retry
        assertEquals(State.RETRACTING, s.b.state());
    }

    @Test
    public void noDipDuringTheDipLoopAndFeedResumesOnlyWhenReady() {
        Sim s = new Sim();
        s.backOffDone = true;
        s.dipAfterKick = new double[]{0.15, 0.25};
        s.b.request();
        while (s.nextBall < 1 && s.t < 3) {
            s.run(s.t + 0.01);
        }
        assertFalse("the dip loop never feeds", s.b.kicker());
        s.ready = false;
        s.run(s.t + 0.2);
        assertFalse(s.b.kicker());
        s.ready = true;
        s.run(s.t + 0.03);
        assertTrue(s.b.kicker());
    }

    @Test
    public void noDipForOneSecondAfterAShotEndsTheVolley() {
        Sim s = new Sim();
        s.backOffDone = true;
        s.dipAfterKick = new double[]{0.15};
        s.balls = 4;
        s.b.request();
        s.run(0.95);
        assertEquals(1, s.b.shots());
        s.balls = 3;                                    // the count says 3 more, but nothing comes out
        s.run(1.85);
        assertEquals(State.FEEDING, s.b.state());
        s.run(1.95);                                    // dip ~0.89 + 1.0 s
        assertEquals(State.CLOSING, s.b.state());
        assertFalse(s.b.kicker());
        s.run(2.4);
        assertEquals(State.BLOCKED, s.b.state());
    }

    /**
     * Flywheel model from SOFTWARE_PLAN / SHOT_SIM: each ball pulls the speed down 6.6 % in 40 ms, it recovers in 0.20 s;
     * the real ReadyGate (1.5 % for 60 ms) and the 3 % dip detector run on it. The kicker must run the whole volley.
     */
    private static class FlywheelSim {
        static final double TARGET = 2600, DIP = 0.066, FALL_S = 0.04, RECOVER_S = 0.20;
        final BlockerSequence b = new BlockerSequence();
        final ReadyGate gate = new ReadyGate();
        final AimGate aim = new AimGate();
        final DipDetector dips = new DipDetector();
        double turretDeg = 180.0;
        double t = 0, kickRun = 0, lastRpm = TARGET, sag = 0, firstPauseT = Double.NaN;
        double[] contactAtKickRun = {0.15, 0.40, 0.65, 0.90};
        final double[] contactT = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        int contacts = 0, balls = 4, kickerPausesInVolley = 0;
        boolean recover = true, lastReady = false;
        final boolean[] readyAtContact = new boolean[4];

        FlywheelSim() {
            gate.tolFrac = 0.015;
            gate.holdS = 0.06;
        }

        double rpm() {
            double drop = sag;
            for (double c : contactT) {
                if (Double.isNaN(c) || t < c) {
                    continue;
                }
                double dt = t - c;
                double d = dt < FALL_S ? DIP * dt / FALL_S
                        : !recover ? DIP : Math.max(0, DIP * (1 - (dt - FALL_S) / RECOVER_S));
                drop = Math.max(drop, d);
            }
            return TARGET * (1 - drop);
        }

        void run(double tEnd) {
            while (t < tEnd) {
                if (b.kicker()) {
                    kickRun += 0.01;
                    if (contacts < contactAtKickRun.length && kickRun >= contactAtKickRun[contacts]) {
                        readyAtContact[contacts] = lastReady;
                        contactT[contacts++] = t;
                    }
                }
                double rpm = rpm();
                boolean dip = dips.update(t, rpm, b.kicker());
                if (dip) {
                    balls--;
                }
                boolean wasKicking = b.kicker();
                boolean aimed = aim.update(t, turretDeg, 180.0);
                lastReady = gate.update(t, rpm, TARGET);
                b.update(t, lastReady, aimed, dip, true, !b.kicker(), true, balls);
                if (wasKicking && !b.kicker() && b.state() == State.FEEDING) {
                    kickerPausesInVolley++;
                    if (Double.isNaN(firstPauseT)) {
                        firstPauseT = t;
                    }
                }
                t += 0.01;
            }
        }
    }

    /** after a ball the feed waits for the flywheel; aim loss after the recovery stops the feed in the very same loop */
    @Test
    public void dipPausesTheFeedUntilRecoveredAndAimLossStopsAtOnce() {
        FlywheelSim s = new FlywheelSim();
        s.run(0.5);
        s.b.request();
        while (s.contacts < 1 && s.t < 3) {
            s.run(s.t + 0.01);
        }
        s.run(s.t + 0.05);                              // inside the first dip: flywheel NOT ready
        assertFalse(s.gate.update(s.t, s.rpm(), FlywheelSim.TARGET));
        assertFalse("no feed on a sagging flywheel", s.b.kicker());
        assertEquals(State.FEEDING, s.b.state());
        while (!s.b.kicker() && s.t < 4) {             // recovered + ready gate: feeds again
            s.run(s.t + 0.01);
        }
        assertTrue(s.b.kicker());
        s.turretDeg = 175.0;                            // turret knocked 5 deg off
        s.run(s.t + 0.01);                              // ONE loop
        assertFalse("aim lost: kicker stops at once", s.b.kicker());
        assertEquals(IndexerCmd.HOLD, s.b.indexer());
        assertEquals(State.FEEDING, s.b.state());
        assertTrue("blocker stays RETRACTED while paused", s.b.retract());
    }

    @Test
    public void everyBallLeavesOnAReadyFlywheel() {
        FlywheelSim s = new FlywheelSim();
        s.run(0.5);                                     // flywheel at speed, gate ready
        s.b.request();
        s.run(5.0);
        assertEquals(4, s.b.shots());
        assertTrue("pauses between the balls", s.kickerPausesInVolley >= 3);
        for (int i = 0; i < 4; i++) {
            assertTrue("ball " + i + " fed on a ready wheel", s.readyAtContact[i]);
        }
        assertEquals(State.BLOCKED, s.b.state());
    }

    @Test
    public void flywheelThatDoesNotRecoverPausesAtTheDipUntilCancelled() {
        FlywheelSim s = new FlywheelSim();
        s.recover = false;
        s.run(0.5);
        s.b.request();
        s.run(4.0);
        assertEquals(1, s.b.shots());
        assertTrue(s.kickerPausesInVolley >= 1);
        assertTrue("paused " + (s.firstPauseT - s.contactT[0]) + " s after the contact",
                s.firstPauseT <= s.contactT[0] + 0.04 + 0.02);
        assertFalse(s.b.kicker());
        s.b.cancel();                                   // driver release / AUTO timeout
        s.run(4.5);
        assertEquals(State.BLOCKED, s.b.state());
    }

    /** BACK_OFF -> RETRACTING -> cancel: CLOSING entered at t = 0.04 */
    private static BlockerSequence closingAt004() {
        BlockerSequence b = new BlockerSequence();
        b.request();
        b.update(0.0, true, false, false, true, true, 4);
        b.update(0.02, true, false, true, true, true, 4);
        assertEquals(State.RETRACTING, b.state());
        b.cancel();
        b.update(0.04, true, false, false, true, true, 4);
        assertEquals(State.CLOSING, b.state());
        return b;
    }

    /** 11 Dec: the callers' still test (|vel| < INDEXER_STILL_TPS = 45) passes for a parked encoder's -20 / 0 / +20 */
    @Test
    public void aParkedEncoderReadingPlusMinus20IsStillAndClosingBlocks() {
        BlockerSequence b = closingAt004();
        double[] noise = {-20, 0, 20};
        double t = 0.06;
        for (int i = 0; b.state() == State.CLOSING && t < 2; i++, t += DT) {
            b.update(t, true, false, false, true, Math.abs(noise[i % 3]) < LR1Config.INDEXER_STILL_TPS, 4);
        }
        assertEquals(State.BLOCKED, b.state());
        assertTrue("blocked at " + t, t - DT <= 0.04 + b.stillS + 0.03);
        assertEquals("", b.capNote());
    }

    /** 11 Dec: CLOSING with the feed read moving for good BLOCKs at the 1 s cap and says why */
    @Test
    public void closingIsCappedAtOneSecond() {
        BlockerSequence b = closingAt004();
        b.idxVelForLog = 300;
        double t = 0.06;
        for (; b.state() == State.CLOSING && t < 3; t += DT) {
            b.update(t, true, false, false, true, false, 4);
            assertTrue(b.retract() || b.state() == State.BLOCKED);
        }
        assertEquals(State.BLOCKED, b.state());
        assertEquals(0.04 + b.closeCapS, t - DT, 0.021);
        assertFalse(b.retract());
        assertTrue(b.capNote(), b.capNote().startsWith("GATE FORCED CLOSED (1.0 s cap) while the indexer read 300 t/s"));
    }
}
