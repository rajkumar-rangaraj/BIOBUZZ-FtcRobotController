package org.firstinspires.ftc.teamcode.lr1.logic;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

/**
 * The v12.1 blocker sequence (SOFTWARE_PLAN, top). There is no servo feedback, so the sequence is proven by timing and
 * by the flywheel dip of the first ball:
 * <ol>
 *   <li>BACK_OFF: indexer -3 mm (~40 ticks) so the stack does not press ball 1 on the pin. Not reached within
 *       0.5 s (LR1Config.BLOCKER_BACKOFF_TIMEOUT_S, measure) = FAULT (fail closed: the blocker never left BLOCK, the
 *       indexer holds);</li>
 *   <li>RETRACTING: blocker -> RETRACT; kick only when shooterReady AND >= 0.71 s since the RETRACT command;</li>
 *   <li>FEEDING: kicker runs (indexer only while the kicker runs) ONLY while shooterReady (for the current target)
 *       AND aimOk - no grace (review 1 Dec): after every ball (dip) the feed pauses until the flywheel is ready
 *       again, so the next ball never leaves on a sagging wheel. The FIRST ball must give a dip within 0.40 s of
 *       KICKER-RUNNING time (paused time does not count); none -> kicker stop, RETRACT again, retry once; still
 *       none -> FAULT_CLOSING ("BLOCKER?"). 1.0 s of kicker-running time without a dip (count wrong, stack empty)
 *       ends the volley, as does ballsLeft 0 after a dip. Aim lost = kicker and indexer stop in the same loop
 *       (FEEDING pauses, the blocker stays RETRACTED);</li>
 *   <li>CLOSING / FAULT_CLOSING: kicker and indexer stopped FIRST; wait until both are still for 0.30 s and no dip
 *       for 0.30 s, then BLOCK (-> BLOCKED / FAULT). 11 Dec: at most {@link #closeCapS} (1.0 s), then BLOCK anyway.</li>
 * </ol>
 * INIT / idle / fault / stop: BLOCK. The blocker never moves while the kicker runs. Pure Java (unit tested); the
 * caller turns the outputs into servo / motor commands and must set the kicker / indexer outputs BEFORE the blocker.
 */
public class BlockerSequence {
    public enum State { BLOCKED, BACK_OFF, RETRACTING, FEEDING, CLOSING, FAULT_CLOSING, FAULT }

    public enum IndexerCmd { HOLD, BACK_OFF, FEED }

    public double backOffTimeoutS = LR1Config.BLOCKER_BACKOFF_TIMEOUT_S;
    public double dwellS = LR1Config.BLOCKER_DWELL_S;
    public double firstDipS = 0.40;
    public double stillS = 0.30;
    /** 11 Dec: CLOSING / FAULT_CLOSING never lasts longer than this - then BLOCK anyway ({@link #capNote()} says why) */
    public double closeCapS = LR1Config.GATE_CLOSING_CAP_S;
    public double noDipCloseS = 1.0;
    public int retries = 1;

    private State state = State.BLOCKED;
    private double stateT = 0, retractT = Double.NaN, lastMoveT = 0, lastDipT = -1e9, lastT = Double.NaN;
    /** kicker-RUNNING time since the feed started / since the last dip (paused time does not count) */
    private double kickRunS = 0, kickSinceDipS = 0;
    private boolean requested = false, cancelRequested = false, firstDipSeen = false;
    private int tries = 0, shots = 0;
    private String fault = "", capNote = "";

    private String capWhy(double t) {
        return String.format(java.util.Locale.US, "GATE FORCED CLOSED (%.1f s cap) while the indexer read %.0f t/s%s",
                closeCapS, idxVelForLog, t - lastDipT < stillS ? " (flywheel dip recent)" : "");
    }

    /** review round 1: the caller's latest indexer speed (t/s), only for the forced-close message (NaN = unknown) */
    public double idxVelForLog = Double.NaN;

    /** why the last close was forced by the cap ("" = none since the last request) */
    public String capNote() {
        return capNote;
    }

    // outputs of the last update
    private boolean retract = false, kicker = false;
    private IndexerCmd indexer = IndexerCmd.HOLD;

    /** driver pressed SHOOT (ignored unless BLOCKED) */
    public void request() {
        requested = true;
    }

    /** driver released SHOOT / AUTO done / a mechanism faulted: stop feeding and close */
    public void cancel() {
        cancelRequested = true;
    }

    /**
     * @param t             time (s)
     * @param shooterReady  flywheel within tolerance (ReadyGate)
     * @param dip           a flywheel dip (ball out) was detected this loop
     * @param backOffDone   the indexer reached the back-off position (signed travel)
     * @param kickerStill   kicker commanded 0 (no feedback: commanded state)
     * @param indexerStill  indexer encoder still
     * @param ballsLeft     balls still held (G407 count); 0 ends the volley
     */
    public void update(double t, boolean shooterReady, boolean dip, boolean backOffDone, boolean kickerStill,
                       boolean indexerStill, int ballsLeft) {
        update(t, shooterReady, true, dip, backOffDone, kickerStill, indexerStill, ballsLeft);
    }

    /**
     * @param aimOk  the turret points at the target (AimGate). Separate from shooterReady on purpose: losing the aim
     *               stops the kicker / indexer feed in the SAME loop (no grace); only the flywheel speed gets the
     *               dip-recovery grace. Kicking starts only with both.
     */
    public void update(double t, boolean shooterReady, boolean aimOk, boolean dip, boolean backOffDone,
                       boolean kickerStill, boolean indexerStill, int ballsLeft) {
        double dt = Double.isNaN(lastT) ? 0 : Math.max(0, Math.min(0.1, t - lastT));
        lastT = t;
        if (state == State.FEEDING && kicker) {             // the kicker ran during the last loop
            kickRunS += dt;
            kickSinceDipS += dt;
        }
        if (!kickerStill || !indexerStill) {
            lastMoveT = t;
        }
        if (dip) {
            lastDipT = t;
        }
        boolean feedOk = false;
        switch (state) {
            case BLOCKED:
                cancelRequested = false;
                if (requested) {
                    requested = false;
                    tries = 0;
                    shots = 0;
                    firstDipSeen = false;
                    capNote = "";
                    enter(State.BACK_OFF, t);
                }
                break;
            case BACK_OFF:
                if (cancelRequested) {
                    cancelRequested = false;
                    enter(State.BLOCKED, t);            // the blocker never left BLOCK
                } else if (backOffDone) {
                    retractT = t;
                    enter(State.RETRACTING, t);
                } else if (t - stateT >= backOffTimeoutS) {
                    fault = "BACK-OFF: indexer did not move back - jammed / encoder?";
                    enter(State.FAULT, t);
                }
                break;
            case RETRACTING:
                if (cancelRequested) {
                    enter(State.CLOSING, t);
                } else if (shooterReady && aimOk && t - retractT >= dwellS) {
                    kickRunS = 0;
                    kickSinceDipS = 0;
                    enter(State.FEEDING, t);
                    feedOk = true;
                }
                break;
            case FEEDING:
                if (dip) {
                    shots++;
                    firstDipSeen = true;
                    kickSinceDipS = 0;
                }
                if (cancelRequested || (firstDipSeen && ballsLeft <= 0)) {
                    enter(State.CLOSING, t);
                } else if (!firstDipSeen && kickRunS >= firstDipS) {
                    tries++;
                    if (tries > retries) {
                        fault = "BLOCKER? no flywheel dip after " + tries + " tries";
                        enter(State.FAULT_CLOSING, t);
                    } else {
                        retractT = t;                       // RETRACT again, dwell again
                        enter(State.RETRACTING, t);
                    }
                } else if (firstDipSeen && kickSinceDipS >= noDipCloseS) {
                    enter(State.CLOSING, t);                // 1 s of kicking without a ball: count wrong / empty
                } else {
                    // no feed in the dip loop itself; afterwards only once the flywheel is ready again
                    feedOk = shooterReady && aimOk && !dip;
                }
                break;
            case CLOSING:
                if (t - lastMoveT >= stillS && t - lastDipT >= stillS) {
                    cancelRequested = false;
                    requested = false;
                    enter(State.BLOCKED, t);
                } else if (t - stateT >= closeCapS) {
                    capNote = capWhy(t);
                    cancelRequested = false;
                    requested = false;
                    enter(State.BLOCKED, t);
                }
                break;
            case FAULT_CLOSING:
                requested = false;
                if (t - lastMoveT >= stillS && t - lastDipT >= stillS) {
                    enter(State.FAULT, t);
                } else if (t - stateT >= closeCapS) {
                    capNote = capWhy(t);
                    enter(State.FAULT, t);
                }
                break;
            case FAULT:
                requested = false;
                break;
            default:
                break;
        }
        // outputs: feed stops at once in every state but FEEDING; the blocker stays RETRACTED while closing
        // (never close on a moving ball)
        retract = state == State.RETRACTING || state == State.FEEDING || state == State.CLOSING
                || state == State.FAULT_CLOSING;
        kicker = state == State.FEEDING && feedOk;
        if (state == State.BACK_OFF) {
            indexer = IndexerCmd.BACK_OFF;
        } else if (kicker) {
            indexer = IndexerCmd.FEED;
        } else {
            indexer = IndexerCmd.HOLD;
        }
    }

    private void enter(State s, double t) {
        state = s;
        stateT = t;
    }

    public State state() {
        return state;
    }

    /** true = command RETRACT, false = BLOCK */
    public boolean retract() {
        return retract;
    }

    public boolean kicker() {
        return kicker;
    }

    public IndexerCmd indexer() {
        return indexer;
    }

    public int shots() {
        return shots;
    }

    public String fault() {
        return fault;
    }

    /** BLOCKED or FAULT: the blocker is commanded to BLOCK and nothing feeds */
    public boolean closed() {
        return state == State.BLOCKED || state == State.FAULT;
    }

    /** clears a FAULT (driver acknowledged); always ends BLOCKED */
    public void reset() {
        state = State.BLOCKED;
        requested = false;
        cancelRequested = false;
        retract = false;
        kicker = false;
        indexer = IndexerCmd.HOLD;
        fault = "";
        capNote = "";
        tries = 0;
        kickRunS = 0;
        kickSinceDipS = 0;
    }
}
