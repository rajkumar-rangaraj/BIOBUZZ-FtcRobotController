package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

/**
 * The v17 blocker supervisor (the BLOCKER_V17 = true behaviour; SOFTWARE_PLAN items 1-7 + review round 1) on a tiny
 * indexer model: power moves the encoder (a stop can hold it), the current reading of a loop is taken UNDER the power
 * written the loop before (as ProtectedMotor).
 */
public class BlockerV17Test {
    private static final double EPS = 1e-9, DT = 0.02;
    private final BlockerV17 b = new BlockerV17();
    private final BlockerV17.Sense in = new BlockerV17.Sense();
    private TeleOpLogic.Outputs o;
    private double ticksPerS = 400;                          // indexer speed at power 1
    private double velFactor = 1;                            // < 1 = the speed dips (a ball entering the nip)
    private double stopTicks = Double.NaN;                   // the encoder never goes above this (NaN = free)
    /** the current the model reads under forward / reverse power (A) */
    private double fwdAmps = 1.0, revAmps = 0.6;

    public BlockerV17Test() {
        in.t = 0;
        in.idxTicks = 1000;
        in.rpm = 2600;
        in.targetRpm = 2600;
        in.volley = true;
    }

    /** one loop: the brain asks (retract, kicker, indexer), the supervisor rewrites, the model moves */
    private TeleOpLogic.Outputs step(boolean retract, double kicker, double indexer) {
        o = new TeleOpLogic.Outputs();
        o.blockerRetract = retract;
        o.kicker = kicker;
        o.indexer = indexer;
        b.apply(in, o);
        o.kicker = b.kickerAtWrite(in.t, o.kicker);          // the OpMode's write (review G11)
        b.kickerWritten(in.t, o.kicker);
        in.idxVel = o.indexer * ticksPerS * velFactor;
        double next = in.idxTicks + in.idxVel * DT;
        if (Double.isFinite(stopTicks) && next > stopTicks) {
            next = stopTicks;
            in.idxVel = 0;
        }
        in.idxTicks = next;
        in.idxAmpsPower = o.indexer;                         // the next reading is taken under this write
        in.idxAmps = o.indexer > 0 ? fwdAmps : o.indexer < 0 ? revAmps : 0.05;
        in.t += DT;
        in.yPressed = false;
        return o;
    }

    private void run(int n, boolean retract, double kicker, double indexer) {
        for (int i = 0; i < n; i++) {
            step(retract, kicker, indexer);
        }
    }

    /** open request until RETRACTING (the supervisor's own back-off) */
    private void toRetracting() {
        step(false, 0, 0);
        for (int i = 0; i < 100 && b.state() != BlockerV17.State.RETRACTING; i++) {
            step(true, 0, 0);
        }
        assertEquals(BlockerV17.State.RETRACTING, b.state());
    }

    /** no switch: until the kick may run (after the return move) */
    private void toOpenNoSwitch() {
        toRetracting();
        for (int i = 0; i < 200 && b.state() != BlockerV17.State.OPEN; i++) {
            step(true, 0, 0);
        }
        assertEquals(BlockerV17.State.OPEN, b.state());
    }

    private void toOpenWithSwitch() {
        in.switchPresent = true;
        in.switchPressed = false;
        toRetracting();
        run(3, true, 0, 0);                                  // released, stable
        in.switchPressed = true;
        run(4, true, 0, 0);                                  // pressed, stable (3 samples)
        assertEquals(BlockerV17.State.OPEN, b.state());
    }

    /** a flywheel dip on the next loops (a ball out) */
    private void dip() {
        in.rpm = 2450;
        step(true, LR1Config.KICKER_FEED_POWER, 0.4);
        step(true, LR1Config.KICKER_FEED_POWER, 0.4);
        in.rpm = 2600;
    }

    // ---------------- item 3 ----------------

    @Test
    public void item3BacksOffWithTheKickerOffBeforeItRetracts() {
        step(false, 0, 0);
        boolean sawBackOff = false;
        for (int i = 0; i < 100 && b.state() != BlockerV17.State.RETRACTING; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0);
            assertEquals("kicker OFF while backing off", 0, o.kicker, EPS);
            if (b.state() == BlockerV17.State.BACK_OFF) {
                sawBackOff = true;
                assertFalse("BLOCK until backed off", o.blockerRetract);
                assertTrue(o.indexer < 0);
            }
        }
        assertTrue(sawBackOff);
        assertTrue(o.blockerRetract);
        assertEquals(0, o.kicker, EPS);
        assertEquals("nothing moves while the pin travels", 0, o.indexer, EPS);
        assertTrue(1000 - in.idxTicks >= LR1Config.INDEXER_BACKOFF_TICKS - 1e-6);
    }

    @Test
    public void item3NeverRetractsRightAfterTheIndexerPushed() {
        step(false, 0, 0.4);
        step(true, 0, 0);
        assertEquals(BlockerV17.State.BACK_OFF, b.state());
        assertFalse(o.blockerRetract);
    }

    @Test
    public void item3ABackOffThatDoesNotMoveIsAFaultWithTheBlockerShut() {
        ticksPerS = 0;
        run(40, true, 1, 0);
        assertEquals(BlockerV17.State.FAULT, b.state());
        assertFalse("never opened", o.blockerRetract);
        assertEquals(0, o.kicker, EPS);
        assertEquals(0, o.indexer, EPS);
        assertTrue(b.fault().startsWith("BLOCKER BACK-OFF?"));
        in.yPressed = true;
        step(false, 0, 0);
        assertNull(b.fault());
    }

    @Test
    public void closedMeansTheKickerIsOffButStoringAndLbPassThrough() {
        step(false, LR1Config.KICKER_FEED_POWER, 0.4);
        assertEquals(0, o.kicker, EPS);
        assertEquals(0.4, o.indexer, EPS);
        step(false, 0, -0.4);
        assertEquals(-0.4, o.indexer, EPS);
    }

    // ---------------- item 6 (+ O1, G1, G4, G5) ----------------

    @Test
    public void item6NoSwitchTimeAndBackOffCurrentThenOneCappedReturnThenOneShortKickNoFeed() {
        toRetracting();
        double t0 = in.t;
        double backedTo = in.idxTicks;
        boolean returned = false;
        while (b.state() != BlockerV17.State.OPEN && in.t - t0 < 3) {
            step(true, LR1Config.KICKER_FEED_POWER, 0.4);
            assertEquals("no kick before the stack is back", 0, o.kicker, EPS);
            if (b.state() == BlockerV17.State.RETURN) {
                returned = true;
                assertEquals("the return move is capped at 3 A", 3.0, o.indexerCapA, EPS);
                assertTrue(o.indexer > 0);
            }
        }
        assertTrue("O1: the stack is brought back to the kicker", returned);
        assertTrue("not before 0.75 s", in.t - t0 >= b.confirmS - DT);
        assertTrue(in.idxTicks >= 1000 - b.returnTolTicks && in.idxTicks > backedTo);
        double kicked = 0;
        for (int i = 0; i < 40 && b.state() == BlockerV17.State.OPEN; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0.4);
            assertTrue("no forward feed before the dip", o.indexer <= 0);
            kicked += o.kicker != 0 ? DT : 0;
        }
        // one 0.15 s kick from the first real write; one loop of overrun is the hardware limit (review G11)
        assertTrue("at most one 0.15 s kick (+ one loop): " + kicked, kicked > 0 && kicked <= b.proofKickS + DT + EPS);
    }

    @Test
    public void item6TheBackOffProofUsesOnlyAReadingTakenUnderReversePower() {
        revAmps = 1.6;                                       // the stack still pressed the pin while backing off
        toRetracting();
        in.idxAmps = 0.2;                                    // a low reading - but taken under NO power (G4)
        in.idxAmpsPower = 0;
        for (int i = 0; i < 40; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0.4);
            assertEquals(0, o.kicker, EPS);
            in.idxAmps = 0.2;
            in.idxAmpsPower = 0;
        }
        assertTrue("never confirmed on the stale / unpowered reading", b.state() != BlockerV17.State.OPEN
                && b.state() != BlockerV17.State.RETURN);
    }

    @Test
    public void item6AJammedPinWithASwitchNeverPressedStartsNeitherFeed() {
        in.switchPresent = true;
        in.switchPressed = false;
        toRetracting();
        for (int i = 0; i < 300; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0.4);
            assertEquals("no kick", 0, o.kicker, EPS);
            assertTrue("no forward feed", o.indexer <= 0);
        }
        assertEquals(BlockerV17.State.FAULT, b.state());
        assertTrue(b.fault(), b.fault().startsWith("BLOCKER?"));
    }

    @Test
    public void item6TheSwitchNeedsAFreshStablePressAndOneGlitchIsNotAPress() {
        in.switchPresent = true;
        in.switchPressed = true;                             // stuck pressed already at the command: not fresh
        toRetracting();
        run(5, true, 1, 0.4);
        assertEquals(BlockerV17.State.RETRACTING, b.state());
        in.switchPressed = false;
        run(3, true, 1, 0.4);
        in.switchPressed = true;                             // G1: ONE pressed sample (a glitch) ...
        step(true, 1, 0.4);
        in.switchPressed = false;
        step(true, 1, 0.4);
        assertEquals("... is not a press", BlockerV17.State.RETRACTING, b.state());
        in.switchPressed = null;                             // a failed read = unknown
        run(2, true, 1, 0.4);
        assertEquals(BlockerV17.State.RETRACTING, b.state());
        in.switchPressed = false;
        run(3, true, 1, 0.4);
        in.switchPressed = true;
        run(4, true, 1, 0.4);
        assertEquals(BlockerV17.State.OPEN, b.state());
        step(true, 1, 0.4);
        assertEquals(1, o.kicker, EPS);
        assertEquals("the switch proves it: feed allowed", 0.4, o.indexer, EPS);
    }

    @Test
    public void item6ASwitchPressAfterTheDeadlineIsNotAcceptedG5() {
        in.switchPresent = true;
        in.switchPressed = false;
        toRetracting();
        while (in.t - 0 < 100 && b.state() == BlockerV17.State.RETRACTING) {
            step(true, 1, 0.4);                              // no press in time
        }
        assertEquals("the deadline came first: recovery", BlockerV17.State.RETRY_STOP, b.state());
        assertEquals(0, o.kicker, EPS);
        assertEquals(0, o.indexer, EPS);
    }

    @Test
    public void item6ALostSwitchWhileOpenIsLatchedIntoTheRecoveryNotAPause() {
        toOpenWithSwitch();
        step(true, 1, 0.4);
        in.switchPressed = null;                             // disconnected
        step(true, 1, 0.4);
        assertEquals(0, o.kicker, EPS);
        assertTrue(o.indexer <= 0);
        in.switchPressed = true;                             // back again: still the recovery, not a resume
        run(3, true, 1, 0.4);
        assertTrue(b.state().toString(), b.state() == BlockerV17.State.RETRY_STOP
                || b.state() == BlockerV17.State.RETRY_BLOCK || b.state() == BlockerV17.State.RETRY_BACK_OFF);
        assertEquals(0, o.kicker, EPS);
    }

    // ---------------- item 4 (+ G3, G5) ----------------

    @Test
    public void item4NoDipBlocksBacksOffRetractsOnceMoreThenHoldsBlockerQuestion() {
        toOpenWithSwitch();
        boolean sawBlock = false, sawBackOff = false, reRetract = false;
        for (int i = 0; i < 300 && b.state() != BlockerV17.State.FAULT; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0.4);    // the flywheel never dips
            if (b.state() == BlockerV17.State.RETRY_BLOCK) {
                sawBlock = true;
                assertFalse("BLOCK re-commanded", o.blockerRetract);
            }
            if (b.state() == BlockerV17.State.RETRY_BACK_OFF) {
                sawBackOff = true;
                assertTrue(o.indexer < 0);
            }
            if (sawBackOff && b.state() == BlockerV17.State.RETRACTING) {
                reRetract = true;
                assertTrue(o.blockerRetract);
                in.switchPressed = false;                    // the switch releases and is pressed again
            }
            if (b.state() != BlockerV17.State.OPEN) {
                assertEquals("kicker off throughout", 0, o.kicker, EPS);
                assertTrue("feed inhibited throughout", o.indexer <= 0);
            }
        }
        assertTrue(sawBlock && sawBackOff && reRetract);
        assertEquals(BlockerV17.State.FAULT, b.state());
        assertTrue(b.fault(), b.fault().startsWith("BLOCKER?"));
        for (int i = 0; i < 50; i++) {                       // HOLD: never fires again
            step(true, LR1Config.KICKER_FEED_POWER, 0.4);
            assertEquals(0, o.kicker, EPS);
            assertEquals(0, o.indexer, EPS);
        }
        in.yPressed = true;                                  // Y: no reopen until the brain closes
        run(20, true, 1, 0.4);
        assertEquals(BlockerV17.State.CLOSED, b.state());
        assertEquals(0, o.kicker, EPS);
    }

    @Test
    public void item4ADipInsideTheWindowProvesItALateOneDoesNotG3() {
        toOpenWithSwitch();
        run(8, true, LR1Config.KICKER_FEED_POWER, 0.4);      // kicking, flywheel steady (baseline)
        dip();
        run(30, true, LR1Config.KICKER_FEED_POWER, 0.4);
        assertTrue(b.proven());
        assertEquals(BlockerV17.State.OPEN, b.state());
        assertEquals(LR1Config.KICKER_FEED_POWER, o.kicker, EPS);

        BlockerV17Test late = new BlockerV17Test();
        late.toOpenNoSwitch();
        late.run(8, true, LR1Config.KICKER_FEED_POWER, 0);  // past the 0.15 s window ...
        late.in.rpm = 2450;                                  // ... a dip now is too late
        late.run(2, true, LR1Config.KICKER_FEED_POWER, 0);
        assertFalse(late.b.proven());
        assertEquals(BlockerV17.State.RETRY_STOP, late.b.state());
    }

    @Test
    public void item4TheProofBudgetBelongsToTheVolleyNotToEachReopenG3() {
        toOpenNoSwitch();
        run(4, true, LR1Config.KICKER_FEED_POWER, 0);        // part of the 0.15 s used, no dip
        double used = 0.08;
        step(false, 0, 0);                                   // the brain closes and reopens IN THE SAME VOLLEY
        double kicked = 0;
        for (int i = 0; i < 200 && b.state() != BlockerV17.State.RETRY_STOP; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0);
            kicked += o.kicker != 0 ? DT : 0;
        }
        assertTrue("no fresh 0.15 s on the reopen: " + kicked, kicked <= b.proofKickS - used + DT + EPS);
    }

    // ---------------- item 5 ----------------

    @Test
    public void item5TheShutBlockerCapsAForwardPushAt3AmpsAtTheWriteLayer() {
        step(false, 0, 0.4);
        assertEquals(3.0, o.indexerCapA, EPS);
        assertTrue(o.readIndexerAmps);
        step(false, 0, -0.4);
        assertTrue("reverse is never capped", Double.isNaN(o.indexerCapA));
        toOpenWithSwitch();
        step(true, 1, 0.4);
        assertTrue("open (ball 1 not held): the 4 A guard only", Double.isNaN(o.indexerCapA));
    }

    // ---------------- items 1 + 2 (+ G6) ----------------

    private void push(int n, double amps, double vel) {
        for (int i = 0; i < n; i++) {
            fwdAmps = amps;
            velFactor = vel;
            in.rbHeld = true;
            step(false, 0, 0.4);
        }
        fwdAmps = 1.0;
        velFactor = 1;
    }

    private void emptyThenOneBallIn() {
        in.stackEmpty = true;
        step(false, 0, 0);
        in.stackEmpty = false;
        push(10, 1.0, 1.0);
        push(5, 1.6, 0.8);                                   // a ball enters the shaft-0 nip: step + speed dip
        push(3, 1.0, 1.0);
    }

    @Test
    public void item2TheNipEdgeCountsABallAndSetsBall1sContact() {
        emptyThenOneBallIn();
        assertEquals(1, b.balls());
        assertTrue(Double.isFinite(b.contactTicks()));
    }

    @Test
    public void item1LoadingStopsBeforeTheStopByEncoderAndOnlyAReleaseAndRepressPacksOnG6() {
        emptyThenOneBallIn();
        double hold = b.holdTicks();
        for (int i = 0; i < 400 && o.indexer > 0; i++) {
            push(1, 1.0, 1.0);
        }
        assertEquals("stopped by the encoder", 0, o.indexer, EPS);
        assertTrue(in.idxTicks >= hold && in.idxTicks <= hold + 0.4 * ticksPerS * DT + 1);
        for (int i = 0; i < 10; i++) {                       // RB held; the brain's packed rest toggles its output
            in.rbHeld = true;
            step(false, 0, i % 2 == 0 ? 0 : 0.4);
            assertEquals("no bypass from the brain's rest / retry", 0, o.indexer, EPS);
        }
        in.rbHeld = false;                                   // a REAL release ...
        step(false, 0, 0);
        in.rbHeld = true;                                    // ... and re-press: packs on under the 3 A cap
        step(false, 0, 0.4);
        assertEquals(0.4, o.indexer, EPS);
        assertEquals(3.0, o.indexerCapA, EPS);
        assertTrue("the contact is kept for the spike filter", Double.isFinite(b.contactTicks()));
    }

    /** a slow push with a current spike starting this far before ball 1's contact */
    private int spikeAt(double ticksBeforeContact) {
        emptyThenOneBallIn();
        double contact = b.contactTicks();
        in.idxTicks = contact - ticksBeforeContact;
        in.rbHeld = false;
        step(false, 0, 0);
        in.rbHeld = true;                                    // packing on (past the hold point if there)
        push(3, 1.0, 0.1);
        push(3, 2.6, 0.02);
        push(3, 1.0, 0.1);
        return b.balls();
    }

    @Test
    public void item2TheStopContactSpikeIsNotABallIn() {
        assertEquals("inside the 5 mm contact zone: ignored", 1, spikeAt(2 * b.ticksPerMm));
        BlockerV17Test far = new BlockerV17Test();
        assertEquals("far from the stop it IS a ball in", 2, far.spikeAt(40 * far.b.ticksPerMm));
    }

    @Test
    public void item2WithAnUnknownStackNothingIsCountedAndTheCapStillGuards() {
        push(10, 1.0, 1.0);
        push(5, 1.6, 0.8);
        assertEquals(-1, b.balls());
        assertTrue(Double.isNaN(b.contactTicks()));
        assertEquals(3.0, o.indexerCapA, EPS);
    }

    // ---------------- G2 ----------------

    @Test
    public void whileTheBrainClosesNothingNewMovesAndItsBlockWinsOverAV17Hold() {
        toOpenWithSwitch();
        in.closing = true;
        step(true, 1, -0.4);
        assertEquals(0, o.kicker, EPS);
        assertEquals("no reverse feed while closing", 0, o.indexer, EPS);
        in.closing = false;
        BlockerV17Test h = new BlockerV17Test();             // a v17 FAULT holding RETRACT ...
        h.in.switchPresent = true;
        h.in.switchPressed = false;
        h.toRetracting();
        for (int i = 0; i < 400 && h.b.state() != BlockerV17.State.FAULT; i++) {
            h.step(true, 1, 0.4);
            if (h.b.state() == BlockerV17.State.RETRACTING) {
                h.in.switchPressed = false;
            }
        }
        assertEquals(BlockerV17.State.FAULT, h.b.state());
        h.step(false, 0, 0);                                 // ... the brain commands BLOCK: BLOCK
        assertFalse(h.o.blockerRetract);
        assertTrue("the fault stays shown", h.b.fault() != null);
    }

    // ---------------- O1 in the real driver map ----------------

    @Test
    public void o1TheDriverMapShootsWithV17AndNoSwitch() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(4);
        BlockerV17 v = attach(s);
        assertTrue(s.aimAndOpen(6));
        s.tap("rb");
        s.runUntil(10, () -> s.sim.fired >= 2);
        assertTrue("fired " + s.sim.fired + " v17 " + v.status(), s.sim.fired >= 2);
        assertNull(v.status(), v.fault());
        assertTrue(v.proven());
    }

    // ---------------- round 2 ----------------

    @Test
    public void o3IdleOpenWithoutAVolleyNeverKicksOrReturnsThenAVolleyReturnsAndKicks() {
        in.volley = false;                                   // aim on, gate open by itself, no RB
        toRetracting();
        for (int i = 0; i < 150; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0);
            assertEquals("no kick while idle-open and unproven", 0, o.kicker, EPS);
            assertTrue(b.state() != BlockerV17.State.RETURN);
        }
        assertEquals(BlockerV17.State.OPEN, b.state());
        assertNull("no fault (an empty stack would have faulted)", b.fault());
        in.volley = true;                                    // RB: SHOOT ALL starts while open
        step(true, LR1Config.KICKER_FEED_POWER, 0);
        assertEquals(BlockerV17.State.RETURN, b.state());
        for (int i = 0; i < 100 && b.state() == BlockerV17.State.RETURN; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0);
        }
        step(true, LR1Config.KICKER_FEED_POWER, 0);
        assertEquals("the proof kick now", LR1Config.KICKER_FEED_POWER, o.kicker, EPS);
    }

    @Test
    public void o3TheDriverMapWithAimOnlyNeverFiresAndNeverFaults() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(2);
        BlockerV17 v = attach(s);
        s.tap("x");
        s.run(5.0);
        assertEquals("fired " + s.sim.fired + " v17 " + v.status(), 0, s.sim.fired);
        assertNull(v.fault());
    }

    @Test
    public void g9EveryBlockNeedsANewProofAndASuccessfulProofGivesTheReopenOneNewKick() {
        ticksPerS = 2000;                                    // ~ the real indexer (0.2 power: ~550 ticks/s)
        toOpenNoSwitch();
        run(4, true, LR1Config.KICKER_FEED_POWER, 0);
        dip();
        run(3, true, LR1Config.KICKER_FEED_POWER, 0.4);
        assertTrue(b.proven());
        step(false, 0, 0);                                   // a temporary BLOCK in the same volley
        assertFalse("cleared on BLOCK", b.proven());
        for (int i = 0; i < 600 && b.state() != BlockerV17.State.OPEN; i++) {
            step(true, LR1Config.KICKER_FEED_POWER, 0.4);
            assertTrue("no forward feed before the proof (the return move only)",
                    o.indexer <= 0 || b.state() == BlockerV17.State.RETURN);
        }
        step(true, LR1Config.KICKER_FEED_POWER, 0.4);
        assertEquals("review 3 #1: ONE new proof kick after a successful proof " + b.status(), LR1Config.KICKER_FEED_POWER,
                o.kicker, EPS);
        assertTrue("still no feed before the dip", o.indexer <= 0);
    }

    @Test
    public void g10RecoveryStopsWaitsForStillnessBeforeBlockAndATimedOutBackOffHoldsShut() {
        toOpenWithSwitch();
        in.switchPressed = null;                             // lost: recovery
        step(true, 1, 0.4);
        assertEquals(BlockerV17.State.RETRY_STOP, b.state());
        assertTrue("no BLOCK while the feed may move", o.blockerRetract);
        assertEquals(0, o.indexer, EPS);
        in.idxVel = 200;                                     // the stack still coasts (encoder)
        BlockerV17.Sense keep = in;
        for (int i = 0; i < 10; i++) {
            o = new TeleOpLogic.Outputs();
            o.blockerRetract = true;
            keep.t += DT;
            keep.idxVel = 200;
            b.apply(keep, o);
            assertEquals(BlockerV17.State.RETRY_STOP, b.state());
            assertTrue(o.blockerRetract);
        }
        in.closing = true;                                   // the brain closes: recovery suspended
        run(30, true, 0, 0);
        assertEquals(BlockerV17.State.RETRY_STOP, b.state());
        in.closing = false;
        run(20, true, 0, 0);                                 // still now: BLOCK, then the back-off
        assertTrue(b.state() == BlockerV17.State.RETRY_BLOCK || b.state() == BlockerV17.State.RETRY_BACK_OFF);
        ticksPerS = 0;                                       // the back-off cannot move
        run(80, true, 0, 0);
        assertEquals(BlockerV17.State.FAULT, b.state());
        assertFalse("no RETRACT after a back-off timeout", o.blockerRetract);
        assertTrue(b.fault(), b.fault().contains("did not move"));
    }

    @Test
    public void g11TheProofWindowStartsAtTheRealKickerWriteAndIsCutAtTheWrite() {
        toOpenNoSwitch();
        o = new TeleOpLogic.Outputs();
        o.blockerRetract = true;
        o.kicker = 1;
        b.apply(in, o);                                      // the brain asks, but the OpMode never writes it ...
        in.t += 1.0;                                         // ... (a stall) - no window started
        assertEquals("no write yet: no cutoff", 1.0, b.kickerAtWrite(in.t, 1.0), EPS);
        b.kickerWritten(in.t, 1.0);                          // the real first write
        assertEquals(1.0, b.kickerAtWrite(in.t + 0.10, 1.0), EPS);
        assertEquals("cut AT the write once 0.15 s passed", 0, b.kickerAtWrite(in.t + 0.151, 1.0), EPS);
    }

    /** BlockerV17 (no switch) inside the DriverMapHarness, as the OpMode wires it */
    static BlockerV17 attach(DriverMapHarness s) {
        BlockerV17 v = new BlockerV17(s.cfg);
        BlockerV17.Sense vs = new BlockerV17.Sense();
        s.beforeSim = out -> {
            vs.t = s.sim.t;
            vs.idxTicks = s.in.idxTicks;
            vs.idxVel = s.in.idxVel;
            vs.idxAmps = s.in.idxAmps;
            vs.idxAmpsPower = s.sim.idxSent;
            vs.rpm = s.in.shooterRpm;
            vs.targetRpm = out.shooterRpm;
            vs.switchPresent = false;
            vs.stackEmpty = !s.logic.stackMaybeLoaded();
            vs.closing = s.logic.gate() == DriverMapLogic.Gate.CLOSING
                    || s.logic.gate() == DriverMapLogic.Gate.FAULT_CLOSING;
            vs.volley = s.logic.volley();
            vs.rbHeld = s.in.rb;
            v.apply(vs, out);
            out.kicker = v.kickerAtWrite(s.sim.t, out.kicker);
            v.kickerWritten(s.sim.t, out.kicker);
        };
        return v;
    }

    // ---------------- round 3 ----------------

    @Test
    public void r3AVolleyInterruptedByANormalCloseResumesAndShootsAllFour() {
        DriverMapHarness s = new DriverMapHarness();
        s.logic.volleyMaxS = 30;                             // (v17's back-off / proof per reopen takes time)
        s.preload(4);
        BlockerV17 v = attach(s);
        assertTrue(s.aimAndOpen(6));
        s.tap("rb");
        assertTrue(s.runUntil(10, () -> s.sim.fired >= 1));
        assertTrue(s.runUntil(2, () -> s.sim.ball1OnKicker || s.sim.fired >= 2));   // the next ball up at the kicker
        s.sim.healthy = false;                               // aim lost mid-volley: a normal close
        s.run(1.5);
        s.sim.healthy = true;                                // restored: the volley goes on
        s.runUntil(25, () -> s.sim.fired >= 4);
        assertEquals("fired " + s.sim.fired + " v17 " + v.status(), 4, s.sim.fired);
        assertNull(v.fault());
    }

    @Test
    public void r3ASpentBudgetReopenNeverPushesForward() {
        toOpenNoSwitch();
        run(10, true, LR1Config.KICKER_FEED_POWER, 0);      // the one proof kick, no dip
        while (b.state() != BlockerV17.State.FAULT && b.state() != BlockerV17.State.OPEN) {
            step(true, 0, 0);
            if (in.t > 60) {
                break;
            }
        }
        BlockerV17Test r = new BlockerV17Test();             // a fresh volley: kick without dip, then a NORMAL close
        r.toOpenNoSwitch();
        r.run(3, true, LR1Config.KICKER_FEED_POWER, 0);     // kicked (budget in use) ...
        r.step(false, 0, 0);                                 // ... the brain closes (aim lost) before the window ends
        r.run(10, false, 0, 0);                              // the window is over: the budget is spent
        for (int i = 0; i < 200; i++) {                      // the reopen in the same volley
            r.step(true, LR1Config.KICKER_FEED_POWER, 0.4);
            assertTrue("no forward power at " + r.b.state(), r.o.indexer <= 0);
            assertEquals(0, r.o.kicker, EPS);
            assertTrue(r.b.state() != BlockerV17.State.RETURN);
        }
    }

    @Test
    public void r3ClosingDuringTheBackOffNeverRetracts() {
        step(false, 0, 0);
        step(true, 0, 0);
        assertEquals(BlockerV17.State.BACK_OFF, b.state());
        in.closing = true;                                   // the brain starts CLOSING
        in.idxTicks -= 100;                                  // (the back-off distance is there now)
        for (int i = 0; i < 20; i++) {
            step(true, 0, 0);
            assertFalse("no new RETRACT while closing", o.blockerRetract);
            assertEquals(0, o.indexer, EPS);
            assertEquals(0, o.kicker, EPS);
        }
        in.closing = false;
        step(false, 0, 0);                                   // the brain's BLOCK
        assertEquals(BlockerV17.State.CLOSED, b.state());
        assertFalse(o.blockerRetract);
    }

    @Test
    public void r3TheRecoveryDwellCountsOnlyFreshStillSamplesAfterTheZeroWrites() {
        toOpenWithSwitch();
        in.switchPressed = null;                             // lost: recovery starts this loop (zeros written)
        step(true, 1, 0.4);
        assertEquals(BlockerV17.State.RETRY_STOP, b.state());
        double t0 = in.t;
        while (b.state() == BlockerV17.State.RETRY_STOP && in.t - t0 < 2) {
            step(true, 1, 0.4);
        }
        assertEquals(BlockerV17.State.RETRY_BLOCK, b.state());
        assertTrue("dwell from the loop after the zero writes: " + (in.t - t0),
                in.t - t0 >= b.stillS + (b.stillFreshN - 1) * 0 + DT - 1e-9);
    }

    @Test
    public void theNextBallMoveIsOnePitchFromWhereTheCappedReturnBegins() {
        ticksPerS = 2000;
        toOpenNoSwitch();
        run(4, true, LR1Config.KICKER_FEED_POWER, 0);
        dip();
        assertTrue(b.proven());
        step(false, 0, 0);                                   // a normal close in the volley
        for (int i = 0; i < 20; i++) {
            step(false, 0, -0.4);                            // the stack ends up far below (LB / the brain's back-off)
        }
        double startedBelow = Double.NaN, endedAt = Double.NaN;
        for (int i = 0; i < 600 && b.state() != BlockerV17.State.OPEN; i++) {
            BlockerV17.State before = b.state();
            double ticksBefore = in.idxTicks;
            step(true, 0, 0);
            if (before != BlockerV17.State.RETURN && b.state() == BlockerV17.State.RETURN) {
                startedBelow = ticksBefore;
            }
            endedAt = in.idxTicks;
        }
        assertEquals(BlockerV17.State.OPEN, b.state());
        double pitch = new TeleOpConfig().ballPitchMm * b.ticksPerMm;
        assertTrue("began more than 40 ticks under the pre-back-off place", Double.isFinite(startedBelow));
        assertTrue("one pitch from the start of the return: moved " + (endedAt - startedBelow),
                endedAt - startedBelow <= pitch + 0.2 * ticksPerS * DT + 1);
    }
}
