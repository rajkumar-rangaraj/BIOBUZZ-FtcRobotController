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
 *   <li>FEEDING: kicker runs (indexer only while the kicker runs). The FIRST ball must give a dip within 0.40 s of
 *       kicking; none -> kicker stop, RETRACT again, retry once; still none -> FAULT_CLOSING ("BLOCKER?"). A normal
 *       shot dip is NOT "not ready": the kicker only pauses when the flywheel is out of tolerance for more than
 *       0.25 s, counted from the later of the readiness loss and the last dip + 0.20 s (dip recovery). No dip for
 *       1.0 s after the last one (count wrong, stack empty) ends the volley. The turret AIM is a separate input with NO
 *       grace: aim lost = kicker and indexer stop in the same loop (FEEDING pauses, the blocker stays RETRACTED);</li>
 *   <li>CLOSING / FAULT_CLOSING: kicker and indexer stopped FIRST; wait until both are still for 0.30 s and no dip
 *       for 0.30 s, then BLOCK (-> BLOCKED / FAULT).</li>
 * </ol>
 * INIT / idle / fault / stop: BLOCK. The blocker never moves while the kicker runs. Pure Java (unit tested); the
 * caller turns the outputs into servo / motor commands and must set the kicker / indexer outputs BEFORE the blocker.
 */
public class BlockerSequence {
    public enum State { BLOCKED, BACK_OFF, RETRACTING, FEEDING, CLOSING, FAULT_CLOSING, FAULT }

    public enum IndexerCmd { HOLD, BACK_OFF, FEED }

    public double backOffTimeoutS = LR1Config.BLOCKER_BACKOFF_TIMEOUT_S;
    public double dwellS = 0.71;
    public double firstDipS = 0.40;
    public double stillS = 0.30;
    public double dipRecoveryS = 0.20;
    public double notReadyGraceS = 0.25;
    public double noDipCloseS = 1.0;
    public int retries = 1;

    private State state = State.BLOCKED;
    private double stateT = 0, retractT = Double.NaN, kickT = Double.NaN, lastMoveT = 0, lastDipT = -1e9;
    private double notReadySince = Double.NaN;
    private boolean requested = false, cancelRequested = false, firstDipSeen = false;
    private int tries = 0, shots = 0;
    private String fault = "";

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
                    kickT = t;
                    notReadySince = Double.NaN;
                    enter(State.FEEDING, t);
                    feedOk = true;
                }
                break;
            case FEEDING:
                if (dip) {
                    shots++;
                    firstDipSeen = true;
                }
                if (cancelRequested || (firstDipSeen && ballsLeft <= 0)) {
                    enter(State.CLOSING, t);
                } else if (!firstDipSeen && t - kickT >= firstDipS) {
                    tries++;
                    if (tries > retries) {
                        fault = "BLOCKER? no flywheel dip after " + tries + " tries";
                        enter(State.FAULT_CLOSING, t);
                    } else {
                        retractT = t;                       // RETRACT again, dwell again
                        enter(State.RETRACTING, t);
                    }
                } else if (firstDipSeen && t - Math.max(lastDipT, kickT) >= noDipCloseS) {
                    enter(State.CLOSING, t);                // no ball for 1 s: the count is wrong / empty
                } else {
                    // evaluate the speed grace every loop (its timer must run even while the aim is lost)
                    boolean speedOk = feedAllowed(t, shooterReady);
                    feedOk = speedOk && aimOk;
                }
                break;
            case CLOSING:
                if (t - lastMoveT >= stillS && t - lastDipT >= stillS) {
                    cancelRequested = false;
                    requested = false;
                    enter(State.BLOCKED, t);
                }
                break;
            case FAULT_CLOSING:
                requested = false;
                if (t - lastMoveT >= stillS && t - lastDipT >= stillS) {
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

    /** SOFTWARE_PLAN: only a speed out of tolerance for > 0.25 s AFTER the 0.20 s dip recovery counts as not ready */
    private boolean feedAllowed(double t, boolean shooterReady) {
        if (shooterReady) {
            notReadySince = Double.NaN;
            return true;
        }
        if (Double.isNaN(notReadySince)) {
            notReadySince = t;
        }
        double from = Math.max(notReadySince, lastDipT + dipRecoveryS);
        return t - from < notReadyGraceS;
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
        tries = 0;
        notReadySince = Double.NaN;
    }
}
