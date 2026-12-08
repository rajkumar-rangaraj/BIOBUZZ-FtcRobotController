package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

/**
 * The v17 blocker supervisor (BLOCKER_V17 = true behaviour; SOFTWARE_PLAN items 1-7) on a tiny indexer model: power
 * moves the encoder, a stack against the stop does not move.
 */
public class BlockerV17Test {
    private static final double EPS = 1e-9, DT = 0.02;
    private final BlockerV17 b = new BlockerV17();
    private final BlockerV17.Sense in = new BlockerV17.Sense();
    private TeleOpLogic.Outputs o;
    private double ticksPerS = 400;                          // indexer speed at power 1 in the model
    /** the stop: the encoder never goes above this (NaN = free) */
    private double stopTicks = Double.NaN;

    public BlockerV17Test() {
        in.t = 0;
        in.idxTicks = 1000;
        in.rpm = 2600;
        in.targetRpm = 2600;
    }

    /** one loop: the brain asks (retract, kicker, indexer), the supervisor rewrites, the model moves */
    private TeleOpLogic.Outputs step(boolean retract, double kicker, double indexer) {
        o = new TeleOpLogic.Outputs();
        o.blockerRetract = retract;
        o.kicker = kicker;
        o.indexer = indexer;
        b.apply(in, o);
        in.idxVel = o.indexer * ticksPerS;
        double next = in.idxTicks + in.idxVel * DT;
        if (Double.isFinite(stopTicks) && next > stopTicks) {
            next = stopTicks;
            in.idxVel = 0;
        }
        in.idxTicks = next;
        in.t += DT;
        in.yPressed = false;
        return o;
    }

    /** the model's back-off current reading (A, the OpMode's indexer.lastAmps()) */
    private double backOffAmps = 0.6;

    /** open request until RETRACTING (back-off done), the switch as given each loop */
    private void toRetracting() {
        step(false, 0, 0);
        for (int i = 0; i < 100 && b.state() != BlockerV17.State.RETRACTING; i++) {
            in.idxAmps = o.indexer < 0 ? backOffAmps : Double.NaN;
            step(true, 0, 0);
        }
        in.idxAmps = backOffAmps;                            // the reading of the last reverse loop
        assertEquals(BlockerV17.State.RETRACTING, b.state());
    }

    // ---------------- item 3 ----------------

    @Test
    public void item3BacksOffWithTheKickerOffBeforeItRetracts() {
        step(false, 0, 0);
        boolean sawBackOff = false;
        for (int i = 0; i < 100 && b.state() != BlockerV17.State.RETRACTING; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0);   // the brain wants open + kicker at once
            assertEquals("kicker OFF while backing off", 0, o.kicker, EPS);
            if (b.state() == BlockerV17.State.BACK_OFF) {
                sawBackOff = true;
                assertFalse("BLOCK until backed off", o.blockerRetract);
                assertTrue(o.indexer < 0);
            }
        }
        assertTrue(sawBackOff);
        assertEquals(BlockerV17.State.RETRACTING, b.state());
        assertTrue(o.blockerRetract);
        assertEquals(0, o.kicker, EPS);
        assertEquals("nothing moves while the pin travels", 0, o.indexer, EPS);
        assertTrue(1000 - in.idxTicks >= LR1Config.INDEXER_BACKOFF_TICKS - 1e-6);
    }

    @Test
    public void item3NeverRetractsRightAfterTheIndexerPushedOrTheKickerRan() {
        step(false, 0, 0.4);                                 // storing (indexer pushes)
        step(true, 0, 0);                                    // open request on the next loop
        assertEquals(BlockerV17.State.BACK_OFF, b.state());
        assertFalse(o.blockerRetract);
        // a brain that already backed off: RETRACT at once
        BlockerV17 c = new BlockerV17();
        BlockerV17.Sense s = new BlockerV17.Sense();
        s.idxTicks = 1000;
        TeleOpLogic.Outputs x = new TeleOpLogic.Outputs();
        c.apply(s, x);
        s.idxTicks = 950;                                    // reversed 50 ticks by the brain (indexer < 0)
        x = new TeleOpLogic.Outputs();
        x.indexer = -0.2;
        c.apply(s, x);
        x = new TeleOpLogic.Outputs();
        x.blockerRetract = true;
        c.apply(s, x);
        assertEquals(BlockerV17.State.RETRACTING, c.state());
        assertTrue(x.blockerRetract);
    }

    @Test
    public void item3ABackOffThatDoesNotMoveIsAFaultWithTheBlockerShut() {
        stopTicks = in.idxTicks;                             // cannot move at all (stuck / dead encoder)
        ticksPerS = 0;
        for (int i = 0; i < 40; i++) {
            step(true, 1, 0);
        }
        assertEquals(BlockerV17.State.FAULT, b.state());
        assertFalse("never opened", o.blockerRetract);
        assertEquals(0, o.kicker, EPS);
        assertEquals(0, o.indexer, EPS);
        assertTrue(b.fault().startsWith("BLOCKER BACK-OFF?"));
        in.yPressed = true;
        step(false, 0, 0);
        assertNull(b.fault());
        assertEquals(BlockerV17.State.CLOSED, b.state());
    }

    @Test
    public void closedMeansTheKickerIsOffButStoringAndLbPassThrough() {
        step(false, LR1Config.KICKER_FEED_POWER, 0.4);       // MANUAL would auto-run the kicker at speed
        assertEquals(0, o.kicker, EPS);
        assertEquals(0.4, o.indexer, EPS);
        step(false, 0, -0.4);
        assertEquals(-0.4, o.indexer, EPS);
    }

    // ---------------- item 6 ----------------

    @Test
    public void item6WithoutASwitchRetractedNeedsTimeAndALowBackOffCurrentThenOneShortKickAndNoFeed() {
        toRetracting();
        double t0 = in.t;
        while (b.state() == BlockerV17.State.RETRACTING && in.t - t0 < 2) {
            step(true, LR1Config.KICKER_FEED_POWER, 0.4);
            if (b.state() == BlockerV17.State.RETRACTING) {
                assertEquals(0, o.kicker, EPS);
                assertEquals(0, o.indexer, EPS);
            }
        }
        assertEquals(BlockerV17.State.OPEN, b.state());
        assertTrue("not before 0.75 s: " + (in.t - t0), in.t - t0 >= b.confirmS - DT);
        in.rpm = 2600;                                       // the flywheel never dips: a jammed pin
        double kicked = 0;
        for (int i = 0; i < 50; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0.4);
            assertTrue("no forward feed before the dip", o.indexer <= 0);
            kicked += o.kicker != 0 ? DT : 0;
        }
        assertTrue("at most one 0.15 s kick: " + kicked, kicked <= b.proofKickS + DT + EPS && kicked > 0);
    }

    @Test
    public void item6AHighBackOffCurrentNeverConfirmsWithoutASwitch() {
        backOffAmps = 1.6;                                   // the stack still pressed the pin
        toRetracting();
        for (int i = 0; i < 100; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0.4);
            assertEquals(0, o.kicker, EPS);
            assertTrue(o.indexer <= 0);
        }
        assertEquals(BlockerV17.State.FAULT, b.state());
        assertTrue(b.fault(), b.fault().contains("RETRACT not proven"));
    }

    @Test
    public void item6AJammedPinWithASwitchNeverPressedStartsNeitherFeed() {
        in.switchPresent = true;
        in.switchPressed = false;                            // never pressed: the pin did not reach RETRACT
        toRetracting();
        for (int i = 0; i < 150; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0.4);
            assertEquals("no kick", 0, o.kicker, EPS);
            assertTrue("no forward feed", o.indexer <= 0);
        }
        assertEquals(BlockerV17.State.FAULT, b.state());
        assertTrue(b.fault(), b.fault().contains("switch"));
    }

    @Test
    public void item6TheSwitchNeedsAFreshPressAfterEachRetractAndALostSignalInhibits() {
        in.switchPresent = true;
        in.switchPressed = true;                             // stuck pressed already at the command: not fresh
        toRetracting();
        for (int i = 0; i < 20; i++) {
            step(true, 1, 0.4);
            assertEquals(BlockerV17.State.RETRACTING, b.state());
            assertEquals(0, o.kicker, EPS);
        }
        in.switchPressed = false;                            // released ...
        step(true, 1, 0.4);
        in.switchPressed = true;                             // ... and pressed again: a FRESH press
        step(true, 1, 0.4);
        assertEquals(BlockerV17.State.OPEN, b.state());
        step(true, 1, 0.4);
        assertEquals(1, o.kicker, EPS);
        assertEquals("the switch proves it: feed allowed", 0.4, o.indexer, EPS);
        in.switchPressed = null;                             // disconnected / lost
        step(true, 1, 0.4);
        assertEquals(0, o.kicker, EPS);
        assertTrue(o.indexer <= 0);
        in.switchPressed = false;                            // released while open
        step(true, 1, 0.4);
        assertEquals(0, o.kicker, EPS);
        assertTrue(o.indexer <= 0);
    }

    // ---------------- item 4 ----------------

    private void toOpenWithSwitch() {
        in.switchPresent = true;
        in.switchPressed = false;
        toRetracting();
        in.switchPressed = true;
        step(true, 0, 0);
        assertEquals(BlockerV17.State.OPEN, b.state());
    }

    @Test
    public void item4NoDipAfterTheKickStopsBacksOffOnceRetractsAgainThenHoldsBlockerQuestion() {
        toOpenWithSwitch();
        int rumbles = 0;
        boolean retried = false;
        for (int i = 0; i < 100 && b.state() != BlockerV17.State.FAULT; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0.4);    // the flywheel never dips
            rumbles += o.rumbleMs > 0 ? 1 : 0;
            if (b.state() == BlockerV17.State.RETRY_BACK_OFF) {
                retried = true;
                assertEquals("kicker stopped", 0, o.kicker, EPS);
                assertTrue("the new back-off", o.indexer < 0);
                assertTrue("RETRACT stays commanded", o.blockerRetract);
            }
        }
        assertTrue(retried);
        assertEquals(BlockerV17.State.FAULT, b.state());
        assertTrue(b.fault(), b.fault().startsWith("BLOCKER?"));
        assertTrue(rumbles > 0);
        for (int i = 0; i < 50; i++) {                       // HOLD: nothing moves, never fires again
            step(true, LR1Config.KICKER_FEED_POWER, 0.4);
            assertEquals(0, o.kicker, EPS);
            assertEquals(0, o.indexer, EPS);
            assertTrue(o.blockerRetract);
        }
        in.yPressed = true;                                  // Y: cleared, but no reopen in this volley
        step(true, LR1Config.KICKER_FEED_POWER, 0.4);
        for (int i = 0; i < 50; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0.4);
            assertEquals(BlockerV17.State.CLOSED, b.state());
            assertEquals(0, o.kicker, EPS);
        }
        step(false, 0, 0);                                   // the brain closes: a new volley may open
        step(true, 0, 0);
        assertTrue(b.state() == BlockerV17.State.BACK_OFF || b.state() == BlockerV17.State.RETRACTING);
    }

    @Test
    public void item4AFirstDipInTimeProvesTheRetractAndTheVolleyGoesOn() {
        toOpenWithSwitch();
        for (int i = 0; i < 8; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0.4);    // kicking, flywheel steady (baseline)
        }
        in.rpm = 2450;                                       // the ball leaves: a dip
        step(true, LR1Config.KICKER_FEED_POWER, 0.4);
        step(true, LR1Config.KICKER_FEED_POWER, 0.4);
        in.rpm = 2600;
        for (int i = 0; i < 60; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0.4);
            assertEquals(BlockerV17.State.OPEN, b.state());
        }
        assertEquals(LR1Config.KICKER_FEED_POWER, o.kicker, EPS);
        assertEquals(0.4, o.indexer, EPS);
        assertNull(b.fault());
    }

    @Test
    public void item4WithoutASwitchTheShortProofKickFailsIntoTheSameRetryAndHold() {
        toRetracting();
        for (int i = 0; i < 200 && b.state() != BlockerV17.State.FAULT; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0.4);
        }
        assertEquals(BlockerV17.State.FAULT, b.state());
        assertTrue(b.fault().startsWith("BLOCKER?"));
    }

    // ---------------- item 5 ----------------

    @Test
    public void item5AForwardPushOnTheShutBlockerIsCutAt3Amps() {
        step(false, 0, 0.4);
        assertEquals(0.4, o.indexer, EPS);
        assertTrue("the current is read while pushing", o.readIndexerAmps);
        in.idxAmps = 2.9;                                    // under the cap: pushes on
        step(false, 0, 0.4);
        assertEquals(0.4, o.indexer, EPS);
        in.idxAmps = 3.1;                                    // ball 1 pressed on the REX
        step(false, 0, 0.4);
        assertEquals("cut at 3 A", 0, o.indexer, EPS);
        in.idxAmps = Double.NaN;
        int rest = 0;
        while (o.indexer == 0 && rest < 50) {
            step(false, 0, 0.4);
            rest++;
        }
        assertTrue("rests ~0.3 s: " + rest, rest >= 13 && rest <= 16);
        assertEquals(0.4, o.indexer, EPS);
        assertEquals("reverse is never capped", -0.4, step(false, 0, -0.4).indexer, EPS);
    }
}
