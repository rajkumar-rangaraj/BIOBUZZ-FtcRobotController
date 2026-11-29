package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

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
        /** time (relative to the kicker start) of the dip of each ball; empty = blocker stuck, no dips */
        double[] dipAfterKick = {0.15, 0.40, 0.65, 0.90};
        double kickStart = Double.NaN;
        int nextBall = 0;
        boolean everKickWhileBlocked = false;

        void run(double tEnd) {
            while (t < tEnd) {
                boolean dip = false;
                if (b.kicker() && Double.isNaN(kickStart)) {
                    kickStart = t;
                }
                if (!b.kicker()) {
                    kickStart = Double.NaN;
                }
                if (b.kicker() && nextBall < dipAfterKick.length && t - kickStart >= dipAfterKick[nextBall]) {
                    dip = true;
                    nextBall++;
                    balls--;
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
    public void backOffTimesOut() {
        Sim s = new Sim();
        s.b.request();
        s.run(0.4);
        assertEquals(State.RETRACTING, s.b.state());
    }

    @Test
    public void noDipRetriesOnceThenFaults() {
        Sim s = new Sim();
        s.dipAfterKick = new double[0];
        s.backOffDone = true;
        s.b.request();
        s.run(1.2);                                     // dwell 0.71 + 0.40 without a dip
        assertEquals(State.RETRACTING, s.b.state());   // retry: RETRACT again, dwell again
        assertFalse(s.b.kicker());
        s.run(2.6);
        assertEquals(State.FAULT, s.b.state());
        assertFalse(s.b.kicker());
        assertFalse("fault = BLOCK", s.b.retract());
        assertTrue(s.b.fault().startsWith("BLOCKER?"));
        s.b.request();
        s.run(3.0);
        assertEquals(State.FAULT, s.b.state());        // stays until reset
        s.b.reset();
        assertEquals(State.BLOCKED, s.b.state());
    }

    @Test
    public void closesOnlyWhenEverythingIsStill() {
        Sim s = new Sim();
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
    public void readyDropMidVolleyStopsKickerAndIndexer() {
        Sim s = new Sim();
        s.backOffDone = true;
        s.b.request();
        s.run(1.0);
        assertTrue(s.b.kicker());
        s.ready = false;
        s.run(1.04);
        assertEquals(State.FEEDING, s.b.state());
        assertFalse(s.b.kicker());
        assertEquals(IndexerCmd.HOLD, s.b.indexer());
        assertTrue("blocker stays RETRACTED", s.b.retract());
    }
}
