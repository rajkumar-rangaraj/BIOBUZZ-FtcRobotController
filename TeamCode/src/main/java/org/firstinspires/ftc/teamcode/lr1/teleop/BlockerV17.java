package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.CurrentStepDetector;
import org.firstinspires.ftc.teamcode.lr1.logic.DipDetector;

import java.util.Locale;

/**
 * The v17 blocker rules (BioBuzzBot2 docs/SOFTWARE_PLAN.md items 1-7, BLOCKER_V17_PROPOSAL.md) as ONE supervisor on
 * top of a TeleOp brain's outputs (RED / BLUE {@link DriverMapLogic}, MANUAL {@link ManualLogic}): the brain still says
 * WHEN it wants the blocker open / the kicker / the indexer; this class decides what really goes out. Used ONLY with
 * {@link LR1Config#BLOCKER_V17} = true (the OpModes call {@link #apply} after the brain); with the flag off nothing
 * here runs. Pure Java (unit tested).
 * <ul>
 *   <li>item 3: an open request first backs the stack off {@link LR1Config#INDEXER_BACKOFF_TICKS} with the KICKER OFF
 *       (unless the brain already did), then RETRACT - never RETRACT right after the kicker ran / the indexer pushed;
 *       the kicker is off whenever the blocker is not confirmed RETRACTED.</li>
 *   <li>item 6: RETRACTED must be CONFIRMED before the kicker or a forward feed. Optional "blockerSwitch": a FRESH
 *       press (released first) of a STABLE reading ({@link #switchStableN} equal samples; a failed read = unknown)
 *       within {@link #confirmS} of the RETRACT command (the deadline is checked BEFORE a press is accepted); a release
 *       / lost signal while open = recovery (below). No switch: RETRACT commanded >= {@link #confirmS} ago AND the
 *       back-off finished below {@link #backOffMaxA} (a reading taken UNDER the reverse power); then (accepted rule,
 *       review O1) ONE forward move under the 3 A cap back to the pre-back-off position, then at most ONE proof kick
 *       of {@link #proofKickS} - no forward feed until the flywheel dip proves the pin is out.</li>
 *   <li>item 4: no dip inside the proof window (from the first kicker WRITE; {@link #firstDipS} with the switch,
 *       {@link #proofKickS} without; a late dip does not count) or a failed return / lost switch = failed retract:
 *       kicker + indexer stop, BLOCK, a new back-off, RETRACT again (feed inhibited throughout), then "BLOCKER?" +
 *       rumble and HOLD - never fire again in this volley. The proof budget belongs to the VOLLEY (the brain's), not
 *       to each reopen. After Y no reopen until the brain closes. A volley with no ball at the kicker gets no dip either
 *       (Y clears).</li>
 *   <li>item 5: blocker shut + forward push = a {@link #heldCapA} cap at the motor-write layer
 *       ({@link TeleOpLogic.Outputs#indexerCapA} -> ProtectedMotor.fwdCap, judged on that write's own reading).</li>
 *   <li>item 1: ball 1's REX contact comes from its nip entry (stack known EMPTY) + {@link #nipToStopMm}; a store push
 *       stops {@link #stopMarginMm} before it by ENCODER; only a real RB release + re-press packs on (3 A cap).</li>
 *   <li>item 2: only the shaft-0 nip edge counts a ball; a spike inside the last {@link #contactZoneMm} before the
 *       contact is ignored (the contact position is kept even while packing past the hold point).</li>
 *   <li>The brain's BLOCK (blockerRetract false) always wins (also over a v17 fault hold); while the brain is
 *       CLOSING nothing new moves.</li>
 * </ul>
 */
public class BlockerV17 {
    public enum State { CLOSED, BACK_OFF, RETRACTING, RETURN, OPEN, RETRY_STOP, RETRY_BLOCK, RETRY_BACK_OFF, FAULT }

    /** what the OpMode measured this loop (fill every field every loop) */
    public static final class Sense {
        public double t;
        /** indexer encoder ticks / speed (ticks/s) */
        public double idxTicks = Double.NaN, idxVel = Double.NaN;
        /** the last indexer current reading (A; NaN = not read) and the power APPLIED while it was read */
        public double idxAmps = Double.NaN, idxAmpsPower = 0;
        /** flywheel speed now and the target the OpMode commands (RPM) */
        public double rpm = Double.NaN, targetRpm = 0;
        /** "blockerSwitch" configured (then {@link #switchPressed}: true / false; null = read failed / lost) */
        public boolean switchPresent;
        public Boolean switchPressed;
        /** Y pressed this loop (an edge): clears a v17 FAULT */
        public boolean yPressed;
        /** the brain says the stack is EMPTY now (STACK EMPTY): the ball count starts again from 0 */
        public boolean stackEmpty;
        /** the brain is CLOSING the blocker (feed stopped, BLOCK once still): nothing new may move */
        public boolean closing;
        /** the brain's SHOOT ALL volley runs (the proof budget belongs to it) */
        public boolean volley;
        /** RB physically held (a release + re-press packs past ball 1's hold point) */
        public boolean rbHeld;
    }

    public double backOffTimeoutS = LR1Config.BLOCKER_BACKOFF_TIMEOUT_S;
    public double backOffTicks = LR1Config.INDEXER_BACKOFF_TICKS;
    public double backOffPower = LR1Config.INDEXER_BACKOFF_POWER;
    /** switch: the press must come within this of the RETRACT command; no switch: RETRACT at least this long ago */
    public double confirmS = 0.75;
    /** no switch: the back-off finished below this current (A) */
    public double backOffMaxA = 1.0;
    /** no switch: RETRACTED not proven within this (s) of the RETRACT command = failed retract */
    public double confirmTimeoutS = 1.5;
    /** the switch reading must be the same this many samples in a row (a zero-filled / glitched read is not trusted) */
    public int switchStableN = 3;
    /** no switch: the proof window (s from the first kicker write); with the switch: the first-dip window */
    public double proofKickS = 0.15, firstDipS = 0.40;
    /** O1: the return move (no switch) - power, stop this close to the pre-back-off position (ticks), give up after */
    public double returnPower = LR1Config.INDEXER_BACKOFF_POWER, returnTolTicks = 5, returnTimeoutS = 0.8;
    /** the retry's BLOCK before its new back-off (s: the crank travels back) */
    public double retryBlockS = 0.6;
    /** forward indexer current cap while ball 1 may be held / during the return move (A) */
    public double heldCapA = 3.0;
    /** shaft-0 nip to ball 1 touching the REX stop (mm). VERIFY (placeholder: nipToKickerPitches x ballPitchMm) */
    public double nipToStopMm;
    public double stopMarginMm = 3.0, contactZoneMm = 5.0;
    public double ticksPerMm;

    private final CurrentStepDetector nip = new CurrentStepDetector();
    private final DipDetector dips = new DipDetector();
    private State state = State.CLOSED;
    private double stateT = 0, lastT = Double.NaN, fwdMaxTicks = Double.NaN, lastKicker = 0, lastIndexer = 0;
    private double retractT = Double.NaN, backOffAmps = Double.NaN, returnToTicks = Double.NaN;
    private double retryFromTicks = Double.NaN, firstKickT = Double.NaN, openKickT = Double.NaN;
    /** recovery: the feed must be still this long (|vel| < stillTicksPerS) before the BLOCK, at most stillMaxS */
    public double stillS = 0.3, stillTicksPerS = 20, stillMaxS = 1.5;
    private double stillSince = Double.NaN, stopWriteT = Double.NaN;
    /** fresh still samples needed after the zero writes (as the brain's stillFreshReadings) */
    public int stillFreshN = 3;
    private int stillN = 0;
    private boolean returned = false, provenThisVolley = false;
    private double returnStillSince = Double.NaN, pitchMm, returnStartTicks = Double.NaN;
    /** review 3 #1: bringing the next ball up after a reopen may take this long (s) */
    public double nextBallTimeoutS = 2.0;
    private boolean viaSwitch = false, swArmed = false, proven = false, retried = false, waitClose = false;
    private boolean faultRetract = false, lastRb = false, passHold = false, holdReached = false;
    private Boolean swStable = null, swLast = null;
    private int swCount = 0, balls = -1;
    private double contactTicks = Double.NaN;
    private String fault = null, note = "";

    public BlockerV17() {
        this(new TeleOpConfig());
    }

    public BlockerV17(TeleOpConfig cfg) {
        nipToStopMm = cfg.nipToKickerPitches * cfg.ballPitchMm;
        pitchMm = cfg.ballPitchMm;
        ticksPerMm = cfg.indexerTicksPerMm;
    }

    /** Rewrites this loop's outputs (blockerRetract, kicker, indexer, indexerCapA, readIndexerAmps, warnings, rumble). */
    public void apply(Sense in, TeleOpLogic.Outputs o) {
        double t = in.t, ticks = in.idxTicks;
        lastT = t;
        if (in.yPressed) {
            clearFault(t);
        }
        // the back-off current: only a reading taken UNDER reverse power (review G4), reset by a forward move
        if (lastIndexer > 0) {
            backOffAmps = Double.NaN;
        } else if (in.idxAmpsPower < 0 && Double.isFinite(in.idxAmps)) {
            backOffAmps = in.idxAmps;
        }
        updateSwitch(in);
        volleyNow = in.volley;
        boolean dip = dips.update(t, in.rpm, lastKicker != 0, in.targetRpm > 0 ? in.targetRpm : Double.NaN)
                && in.targetRpm > 0;
        boolean want = o.blockerRetract;
        double kick = o.kicker, idx = o.indexer;
        o.indexerCapA = Double.NaN;
        boolean newPress = in.rbHeld && !lastRb;
        lastRb = in.rbHeld;
        if (lastIndexer > 0 || Double.isNaN(fwdMaxTicks) || (Double.isFinite(ticks) && ticks > fwdMaxTicks)) {
            fwdMaxTicks = ticks;                            // the highest position since the last forward command
        }
        if (in.stackEmpty) {
            balls = 0;
            contactTicks = Double.NaN;
            passHold = holdReached = false;
        }

        // ---- the brain's BLOCK always wins (review G2); a new volley gets a new proof budget ----
        if (!want) {
            if (state != State.FAULT) {
                enter(State.CLOSED, t);
            }
            waitClose = false;
            proven = false;                                 // review G9: every BLOCK needs a new proof
            if (!in.volley) {
                firstKickT = Double.NaN;                    // the one-kick budget belongs to the volley
                retried = false;
                provenThisVolley = false;
            }
        }

        // ---- items 1 / 2 / 5 with the blocker shut ----
        if (state == State.CLOSED && lastIndexer > 0 && Double.isFinite(in.idxAmps) && in.idxAmpsPower > 0
                && nip.update(t, in.idxAmps, Math.abs(in.idxVel))) {
            boolean atStop = Double.isFinite(contactTicks) && Double.isFinite(ticks)
                    && ticks >= contactTicks - contactZoneMm * ticksPerMm;
            if (!atStop && balls >= 0) {
                if (balls == 0 && Double.isFinite(ticks)) {
                    contactTicks = ticks + nipToStopMm * ticksPerMm;   // item 1: where ball 1 meets the REX
                    passHold = holdReached = false;
                }
                balls++;
            }
        }
        if (state == State.CLOSED && idx > 0) {
            double hold = contactTicks - stopMarginMm * ticksPerMm;
            if (Double.isFinite(hold) && Double.isFinite(ticks) && !passHold) {
                if (newPress && holdReached) {
                    passHold = true;                        // a real RB release + re-press: pack on (3 A cap)
                } else if (ticks >= hold) {
                    holdReached = true;
                    idx = 0;
                    note = "ball 1 at the stop (encoder) - release RB, press again to pack the rest";
                }
            }
            if (idx > 0) {
                o.indexerCapA = heldCapA;                   // item 5: ball 1 may sit on the stop
            }
        }

        // ---- the brain is CLOSING: handled FIRST (review 3) - no new RETRACT, no state advance, nothing moves; the
        // last blocker command stays until the brain's BLOCK (a v17 back-off that never retracted stays BLOCK) ----
        boolean freeze = in.closing && state != State.CLOSED && state != State.FAULT;
        if (in.closing && state == State.BACK_OFF) {
            enter(State.CLOSED, t);
        }

        // ---- the open sequence ----
        boolean openWanted = want && !in.closing && !waitClose;
        if (state == State.CLOSED && openWanted) {
            if (backedOff(ticks) && lastKicker == 0 && lastIndexer <= 0) {
                startRetract(t);
            } else {
                enter(State.BACK_OFF, t);
            }
        }
        if (state == State.BACK_OFF && !freeze) {
            idx = -backOffPower;
            if (backedOff(ticks)) {
                idx = 0;
                startRetract(t);
            } else if (t - stateT > backOffTimeoutS) {
                faultHold(t, false, "BLOCKER BACK-OFF? the stack did not back off " + (int) backOffTicks
                        + " ticks - blocker kept shut (Y clears)", o);
            }
        }
        if (state == State.RETRACTING && !freeze) {
            idx = 0;
            if (in.switchPresent) {
                if (t - retractT > confirmS) {              // the deadline FIRST (review G5)
                    failed(t, "no fresh RETRACTED switch press within " + confirmS + " s", o);
                } else if (Boolean.FALSE.equals(swStable)) {
                    swArmed = true;
                } else if (Boolean.TRUE.equals(swStable) && swArmed) {
                    viaSwitch = true;
                    confirmed(t, o);
                }
            } else if (t - retractT >= confirmS && Double.isFinite(backOffAmps) && backOffAmps < backOffMaxA) {
                viaSwitch = false;
                confirmed(t, o);
            } else if (t - retractT > confirmTimeoutS) {
                failed(t, "RETRACT not proven (back-off current " + (Double.isFinite(backOffAmps)
                        ? String.format(Locale.US, "%.1f A", backOffAmps) : "not read") + ")", o);
            }
        }
        if (state == State.RETURN && !freeze) {
            kick = 0;
            idx = returnPower;                              // O1: ONE capped move back to the pre-back-off place
            o.indexerCapA = heldCapA;
            // review 3 #1: a reopen after a proof that SUCCEEDED in this volley may bring the NEXT ball up (a normal
            // close can leave it anywhere below the kicker): on, still 3 A capped, until it stands at the stopped
            // kicker (stall) or one ball pitch past the pre-back-off place - then its one proof kick
            if (Double.isNaN(returnStartTicks)) {
                returnStartTicks = ticks;                   // where THIS return move begins
            }
            // review: the next-ball move is limited to ONE pitch from where the capped return BEGAN (not from the
            // pre-back-off place - that would allow a pitch plus the back-off)
            double target = provenThisVolley ? returnStartTicks + pitchMm * ticksPerMm : returnToTicks - returnTolTicks;
            boolean still = Double.isFinite(in.idxVel) && Math.abs(in.idxVel) < stillTicksPerS;
            returnStillSince = !still ? Double.NaN : Double.isNaN(returnStillSince) ? t : returnStillSince;
            boolean atKicker = provenThisVolley && t - stateT >= 0.15 && !Double.isNaN(returnStillSince)
                    && t - returnStillSince >= 0.10;
            if ((Double.isFinite(ticks) && ticks >= target) || atKicker) {
                idx = 0;
                returned = true;
                enter(State.OPEN, t);
            } else if (t - stateT > (provenThisVolley ? nextBallTimeoutS : returnTimeoutS)) {
                failed(t, "the stack did not come back to the kicker (pin in the way?)", o);
            }
        }
        // a dip is judged in EVERY state (also while the brain closes after an aim loss): a ball out inside the proof
        // window proves the retract
        double ws = windowStart();
        if (dip && !proven && Double.isFinite(ws) && t <= ws + window()) {
            proven = true;                                  // a ball went out INSIDE the window: the pin is out
            firstKickT = Double.NaN;                        // review 3 #1: a re-RETRACT later gets ONE new proof kick
            provenThisVolley = true;
        }
        if (dip) {
            if (balls > 0) {
                balls--;
            }
            contactTicks = Double.NaN;                      // the next top ball's place is not known
            passHold = holdReached = false;
        }
        if (state == State.OPEN && !freeze) {
            if (viaSwitch && !Boolean.TRUE.equals(swStable)) {
                failed(t, "RETRACTED switch released / lost while open", o);
            } else if (!proven) {
                if (!viaSwitch) {
                    idx = Math.min(0, idx);                 // no feed until the dip proves the pin is out
                }
                if (!in.volley) {
                    kick = 0;                               // review O3: idle OPEN, unproven - no proof kick
                    note = "open, not proven - RB (SHOOT ALL) does the proof kick";
                } else if (!viaSwitch && Double.isNaN(openKickT) && budgetSpent(t)) {
                    kick = 0;                               // G9: the volley's one proof kick is used - a NEW volley
                    note = "proof kick already used in this volley - close and start a new volley";
                } else if (!viaSwitch && !returned) {
                    kick = 0;                               // O3: a volley started while open: bring ball 1 back
                    idx = 0;
                    enter(State.RETURN, t);
                } else if (Double.isFinite(ws) && t >= ws + window()) {
                    failed(t, "no flywheel dip within " + window() + " s of the kick", o);
                }
            } else {
                note = "";
            }
        }
        if (state == State.RETRY_STOP && !freeze) {
            // review G10: stop the feed and wait until the encoder shows it STILL, then BLOCK
            kick = 0;
            idx = 0;
            // review 4: THIS loop writes the zeros; the dwell counts only FRESH samples from the next loop on
            if (Double.isNaN(stopWriteT)) {
                stopWriteT = t;
                stillN = 0;
                stillSince = Double.NaN;
            } else {
                boolean still = Double.isFinite(in.idxVel) && Math.abs(in.idxVel) < stillTicksPerS
                        && lastKicker == 0 && lastIndexer == 0;
                stillN = still ? stillN + 1 : 0;
                stillSince = !still ? Double.NaN : Double.isNaN(stillSince) ? t : stillSince;
            }
            if (stillN >= stillFreshN && !Double.isNaN(stillSince) && t - stillSince >= stillS) {
                enter(State.RETRY_BLOCK, t);
            } else if (t - stateT > stillMaxS) {
                faultHold(t, true, "BLOCKER? the feed never stood still - HOLD (Y clears)", o);
            }
        }
        if (state == State.RETRY_BLOCK && !freeze) {
            kick = 0;
            idx = 0;
            if (t - stateT >= retryBlockS) {
                retryFromTicks = ticks;
                enter(State.RETRY_BACK_OFF, t);
            }
        }
        if (state == State.RETRY_BACK_OFF && !freeze) {
            kick = 0;
            idx = -backOffPower;
            boolean done = Double.isFinite(ticks) && Double.isFinite(retryFromTicks)
                    && retryFromTicks - ticks >= backOffTicks;
            if (done) {
                idx = 0;
                startRetract(t);                            // encoder-confirmed reverse: RETRACT once more
            } else if (t - stateT > backOffTimeoutS) {
                idx = 0;
                faultHold(t, false, "BLOCKER? the retry back-off did not move - HOLD, blocker shut (Y clears)", o);
            }
        }
        if (in.closing || state == State.FAULT) {
            kick = 0;                                       // nothing new moves while the brain closes / on HOLD
            idx = 0;
        }
        if (state != State.OPEN) {
            kick = 0;                                       // the kicker runs only with the blocker CONFIRMED
        }
        if (state == State.RETRY_STOP || state == State.RETRY_BLOCK || state == State.RETRY_BACK_OFF) {
            kick = 0;                                       // recovery: the feed stays inhibited throughout
            idx = state == State.RETRY_BACK_OFF && !in.closing ? idx : 0;
        }
        boolean retract = state == State.RETRACTING || state == State.RETURN || state == State.OPEN
                || state == State.RETRY_STOP || (state == State.FAULT && faultRetract);
        o.blockerRetract = want && retract;                 // the brain's BLOCK always wins
        o.kicker = kick;
        o.indexer = idx;
        o.readIndexerAmps = o.readIndexerAmps || idx != 0 || state == State.RETRACTING;
        if (fault != null) {
            o.warnings.add(fault);
        }
        lastKicker = kick;
        lastIndexer = idx;
    }

    private double window() {
        return viaSwitch ? firstDipS : proofKickS;
    }

    /** the proof window starts at the first ACTUAL kicker write: per volley without the switch, per open with it */
    private double windowStart() {
        return viaSwitch ? openKickT : firstKickT;
    }

    /** no switch: the volley's one proof kick was already used (and its window is over) */
    private boolean budgetSpent(double t) {
        return Double.isFinite(firstKickT) && t >= firstKickT + proofKickS;
    }

    /**
     * Review G11: the kicker command right at the WRITE (OpMode): 0 once the proof window (from the first actual write)
     * is over - one loop of overrun past it is the hardware limit (the loop period).
     */
    public double kickerAtWrite(double now, double cmd) {
        if (cmd == 0 || state != State.OPEN || proven) {
            return state == State.OPEN || cmd == 0 ? cmd : 0;
        }
        double ws = windowStart();
        return Double.isFinite(ws) && now - ws >= window() ? 0 : cmd;
    }

    /** Review G11: the OpMode wrote this kicker power at {@code tWrite}: the proof window starts at the first nonzero */
    public void kickerWritten(double tWrite, double power) {
        if (power == 0 || state != State.OPEN || proven) {
            return;
        }
        if (Double.isNaN(openKickT)) {
            openKickT = tWrite;                             // the first kick of this open
        }
        if (!viaSwitch && Double.isNaN(firstKickT)) {
            firstKickT = tWrite;                            // the volley's one proof kick (no switch)
        }
    }

    private void updateSwitch(Sense in) {
        Boolean v = in.switchPresent ? in.switchPressed : null;
        if (v == null) {
            swStable = null;                                // failed / lost read: unknown (inhibits)
            swLast = null;
            swCount = 0;
            return;
        }
        swCount = v.equals(swLast) ? swCount + 1 : 1;
        swLast = v;
        if (swCount >= switchStableN) {
            swStable = v;
        } else if (swStable != null && !swStable.equals(v)) {
            swStable = null;                                // changing: not stable yet
        }
    }

    /** RETRACTED confirmed: a retry never fires again (HOLD); without the switch the stack returns first (O1) */
    private boolean volleyNow = false;

    private void confirmed(double t, TeleOpLogic.Outputs o) {
        if (retried) {
            faultHold(t, true, "BLOCKER? retried once - no more shots this volley, HOLD (Y clears; close with B / RB)",
                    o);
        } else if (!viaSwitch && !proven && Double.isFinite(returnToTicks) && volleyNow && !budgetSpent(t)) {
            enter(State.RETURN, t);                         // O3: only when a volley wants the proof kick
        } else {
            enter(State.OPEN, t);
        }
    }

    /** item 4: a failed retract - BLOCK, a new back-off, RETRACT again once; already retried = HOLD */
    private void failed(double t, String why, TeleOpLogic.Outputs o) {
        o.rumbleMs = Math.max(o.rumbleMs, 300);
        if (retried) {
            faultHold(t, true, "BLOCKER? " + why + " - HOLD (Y clears; close with B / RB)", o);
        } else {
            retried = true;
            note = why + ": stop, wait still, BLOCK, back off, RETRACT again";
            stillSince = Double.NaN;
            stopWriteT = Double.NaN;
            enter(State.RETRY_STOP, t);
        }
    }

    private void faultHold(double t, boolean retract, String why, TeleOpLogic.Outputs o) {
        fault = why;
        faultRetract = retract;
        waitClose = true;                                   // after Y: no reopen until the brain closes
        o.rumbleMs = Math.max(o.rumbleMs, 500);
        enter(State.FAULT, t);
    }

    /** Y: clear a v17 FAULT (no reopen until the brain closes) */
    public void clearFault(double t) {
        if (state == State.FAULT) {
            fault = null;
            faultRetract = false;
            enter(State.CLOSED, t);
        }
    }

    private boolean backedOff(double ticks) {
        return Double.isFinite(ticks) && Double.isFinite(fwdMaxTicks) && fwdMaxTicks - ticks >= backOffTicks;
    }

    private void startRetract(double t) {
        retractT = t;
        returnStillSince = Double.NaN;
        returnStartTicks = Double.NaN;
        swArmed = false;
        returned = false;
        openKickT = Double.NaN;
        if (!retried) {
            returnToTicks = fwdMaxTicks;                    // where the stack was before the back-off
        }
        enter(State.RETRACTING, t);
    }

    private void enter(State s, double t) {
        if (s != state) {
            state = s;
            stateT = t;
        }
    }

    /** balls counted in (-1 = unknown) */
    public int balls() {
        return balls;
    }

    /** ball 1's encoder hold point (contact - margin; NaN = unknown) */
    public double holdTicks() {
        return contactTicks - stopMarginMm * ticksPerMm;
    }

    /** ball 1's computed REX contact (ticks; NaN = unknown) */
    public double contactTicks() {
        return contactTicks;
    }

    public State state() {
        return state;
    }

    /** the v17 fault text (null = none) */
    public String fault() {
        return fault;
    }

    /** the retract was proven by a dip in this volley */
    public boolean proven() {
        return proven;
    }

    /** short status for the screen */
    public String status() {
        return state + (fault != null ? " - " + fault : note.isEmpty() ? "" : " - " + note);
    }
}
