package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.BlockerSequence;
import org.firstinspires.ftc.teamcode.lr1.logic.G407Counter;
import org.junit.Before;
import org.junit.Test;

public class ShootControlTest {
    private static final double RPM = 2600, DT = 0.02;
    private ShootControl s;
    private G407Counter g;
    private double t, ticks, rpm;

    @Before
    public void setUp() {
        s = new ShootControl(new TeleOpConfig());
        g = new G407Counter();
        g.setHeld(3);
        t = 0;
        ticks = 0;
        rpm = RPM;
    }

    /** one loop; the indexer moves with its command (back-off goes negative) */
    private void loop(boolean trigger, boolean interlock, boolean ready, boolean aim) {
        s.update(t, trigger, interlock, ready, aim, rpm, RPM, ticks, s.indexerPower() * 2800, true, g);
        ticks += s.indexerPower() * 2800 * DT;
        t += DT;
    }

    private void run(double secs, boolean trigger, boolean interlock, boolean ready, boolean aim) {
        for (int i = 0; i < Math.round(secs / DT); i++) {
            loop(trigger, interlock, ready, aim);
        }
    }

    @Test
    public void holdBacksOffRetractsDwellsThenFeedsOnlyWhenReadyAndAimed() {
        loop(true, true, true, true);
        assertEquals(BlockerSequence.State.BACK_OFF, s.seq.state());
        assertTrue(s.indexerPower() < 0);
        assertFalse(s.retract());
        run(0.2, true, true, true, true);
        assertEquals(BlockerSequence.State.RETRACTING, s.seq.state());
        assertTrue(s.retract());
        assertEquals(0.0, s.kickerPower(), 0);
        run(0.5, true, true, true, true);                    // < 0.71 s dwell: no kick yet
        assertEquals(0.0, s.kickerPower(), 0);
        run(0.4, true, true, false, true);                   // dwell over but not ready: still no kick
        assertEquals(0.0, s.kickerPower(), 0);
        run(0.1, true, true, true, false);                   // ready but not aimed: no kick
        assertEquals(0.0, s.kickerPower(), 0);
        loop(true, true, true, true);
        assertEquals(LR1Config.KICKER_FEED_POWER, s.kickerPower(), 0);
        assertTrue(s.indexerPower() > 0);
    }

    private void toFeeding() {
        loop(true, true, true, true);
        run(1.0, true, true, true, true);
        assertEquals(BlockerSequence.State.FEEDING, s.seq.state());
        assertTrue(s.kickerPower() > 0);
    }

    @Test
    public void aimLossStopsTheFeedInTheSameLoop() {
        toFeeding();
        loop(true, true, true, false);
        assertEquals(0.0, s.kickerPower(), 0);
        assertEquals(0.0, s.indexerPower(), 0);
        assertTrue("the blocker stays RETRACTED while paused", s.retract());
        loop(true, true, true, true);
        assertTrue(s.kickerPower() > 0);
    }

    @Test
    public void releaseStopsTheFeedAtOnceAndBlocksOnlyWhenStill() {
        toFeeding();
        rpm = RPM * 0.95;                                    // first ball out: a dip
        loop(true, true, true, true);
        loop(true, true, true, true);                        // the 2nd low reading confirms it
        assertTrue(s.dip());
        assertEquals(2, g.held());                           // count OUT
        rpm = RPM;
        loop(false, true, true, true);                       // release
        assertEquals(0.0, s.kickerPower(), 0);
        assertEquals(0.0, s.indexerPower(), 0);
        assertTrue("never close on a moving ball", s.retract());
        run(0.2, false, true, true, true);
        assertTrue(s.retract());
        run(0.2, false, true, true, true);
        assertFalse("BLOCK after 0.30 s of stillness", s.retract());
        assertEquals(BlockerSequence.State.BLOCKED, s.seq.state());
    }

    @Test
    public void interlockLossCancelsAndHeldTriggerNeedsANewPress() {
        toFeeding();
        rpm = RPM * 0.95;
        loop(true, true, true, true);
        loop(true, true, true, true);                        // the 2nd low reading confirms it
        rpm = RPM;
        loop(true, false, true, true);                       // e.g. a turret fault
        assertEquals(0.0, s.kickerPower(), 0);
        run(0.5, true, false, true, true);
        assertEquals(BlockerSequence.State.BLOCKED, s.seq.state());
        run(0.5, true, true, true, true);                    // still held: no new volley by itself
        assertEquals(BlockerSequence.State.BLOCKED, s.seq.state());
        loop(false, true, true, true);
        loop(true, true, true, true);                        // a new press
        assertEquals(BlockerSequence.State.BACK_OFF, s.seq.state());
    }

    @Test
    public void afterEachBallTheFeedWaitsForTheFlywheel() {
        toFeeding();
        rpm = RPM * 0.95;
        loop(true, true, true, true);                        // dip
        loop(true, true, true, true);                        // the 2nd low reading confirms it
        assertTrue(s.dip());
        assertEquals(0.0, s.kickerPower(), 0);
        run(0.3, true, true, false, true);                   // flywheel recovering: not ready -> no feed, no grace
        assertEquals(0.0, s.kickerPower(), 0);
        assertTrue(s.retract());
        rpm = RPM;
        loop(true, true, true, true);
        assertEquals("ReadyGate's 60 ms is not enough: no dip baseline yet", 0.0, s.kickerPower(), 0);
        double back = t;
        while (s.kickerPower() == 0 && t - back < 0.5) {
            loop(true, true, true, true);
        }
        assertTrue(s.kickerPower() > 0);
        assertTrue(s.dipBaselineValid());
        assertEquals("the feed restarts once 0.15 s of readings are in the band", 0.16, t - back, 0.03);
    }

    @Test
    public void aBallRightAfterTheRestartIsStillCounted() {
        toFeeding();
        rpm = RPM * 0.95;
        loop(true, true, true, true);
        loop(true, true, true, true);
        assertEquals(2, g.held());
        run(0.2, true, true, false, true);                   // recovering
        rpm = RPM;
        while (s.kickerPower() == 0) {
            loop(true, true, true, true);
        }
        rpm = RPM * 0.95;                                    // the next ball leaves in the very next loops
        loop(true, true, true, true);
        loop(true, true, true, true);
        assertTrue(s.dip());
        assertEquals(1, g.held());
    }

    @Test
    public void nanRpmNeverCountsAShotNorFeeds() {
        toFeeding();
        rpm = Double.NaN;                                    // a dropped velocity sample
        loop(true, true, true, true);
        assertFalse(s.dip());
        assertEquals(3, g.held());
        assertEquals(0.0, s.kickerPower(), 0);
        rpm = RPM;
        loop(true, true, true, true);
        assertFalse("back to the old speed is not a dip either", s.dip());
        assertTrue(s.kickerPower() > 0);
    }

    @Test
    public void heldZeroAfterADipEndsTheVolley() {
        g.setHeld(1);
        toFeeding();
        rpm = RPM * 0.95;
        loop(true, true, true, true);
        loop(true, true, true, true);                        // the 2nd low reading confirms it
        assertEquals(0, g.held());
        assertEquals(BlockerSequence.State.CLOSING, s.seq.state());
        assertEquals(0.0, s.kickerPower(), 0);
    }

    @Test
    public void noVolleyOutsideTheLoadRange() {
        s.update(t, true, true, true, true, rpm, RPM, ticks, 0, false, g);
        assertEquals(BlockerSequence.State.BLOCKED, s.seq.state());
    }

    @Test
    public void disarmStopsAndNeedsAFreshPress() {
        toFeeding();
        s.disarm();
        loop(true, true, true, true);
        assertEquals(0.0, s.kickerPower(), 0);
        run(0.6, true, true, true, true);
        assertEquals(BlockerSequence.State.BLOCKED, s.seq.state());
        loop(false, true, true, true);
        loop(true, true, true, true);
        assertEquals(BlockerSequence.State.BACK_OFF, s.seq.state());
    }

    @Test
    public void noPressWithoutInterlock() {
        loop(true, false, true, true);
        assertEquals(BlockerSequence.State.BLOCKED, s.seq.state());
        assertFalse(s.retract());
        assertFalse(s.active());
    }

    @Test
    public void noVolleyWithZeroCounted() {
        g.setHeld(0);
        loop(true, true, true, true);
        assertEquals(BlockerSequence.State.BLOCKED, s.seq.state());
        assertFalse(s.retract());
    }

    @Test
    public void indexerHoldsOutsideTheLoadRange() {
        toFeeding();
        s.update(t, true, true, true, true, rpm, RPM, ticks, 0, false, g);
        assertTrue(s.kickerPower() > 0);
        assertEquals(0.0, s.indexerPower(), 0);
    }

    @Test
    public void staleReadyFlagButThisSampleOutOfTheBandDoesNotFeed() {
        toFeeding();
        rpm = RPM * 0.96;                                    // the ready flag (last loop) still says ready
        s.update(t, true, true, true, true, rpm, RPM, ticks, 0, true, g);
        assertEquals(0.0, s.kickerPower(), 0);
        assertEquals(0.0, s.indexerPower(), 0);
    }

    @Test
    public void anInvalidRpmSampleReachesTheDetectorAndBreaksAPendingDip() {
        toFeeding();
        rpm = RPM * 0.95;
        loop(true, true, true, true);                        // first low reading
        rpm = Double.NaN;
        loop(true, true, true, true);                        // dropped sample: forwarded, clears the candidate
        rpm = RPM * 0.95;
        loop(true, true, true, true);
        assertFalse("no shot from two low readings around a NaN", s.dip());
        assertEquals(3, g.held());
    }}
