package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * The v12.1 blocker sequence (SOFTWARE_PLAN, top). There is no servo feedback, so the sequence is proven by timing and
 * by the flywheel dip of the first ball:
 * <ol>
 *   <li>BACK_OFF: indexer -3 mm (~40 ticks) so the stack does not press ball 1 on the pin;</li>
 *   <li>RETRACTING: blocker -> RETRACT; kick only when shooterReady AND >= 0.71 s since the RETRACT command;</li>
 *   <li>FEEDING: kicker runs (indexer only while the kicker runs). The FIRST ball must give a dip within 0.40 s of
 *       kicking; none -> kicker stop, RETRACT again, retry once; still none -> FAULT ("BLOCKER?", HOLD);</li>
 *   <li>CLOSING: after the last shot (or cancel) wait until kicker AND indexer are still for 0.30 s and no dip for
 *       0.30 s, then BLOCK.</li>
 * </ol>
 * INIT / idle / fault / stop: BLOCK. The blocker never moves while the kicker runs. Pure Java (unit tested); the
 * caller turns the outputs into servo / motor commands.
 */
public class BlockerSequence {
    public enum State { BLOCKED, BACK_OFF, RETRACTING, FEEDING, CLOSING, FAULT }

    public enum IndexerCmd { HOLD, BACK_OFF, FEED }

    public double backOffTimeoutS = 0.30;
    public double dwellS = 0.71;
    public double firstDipS = 0.40;
    public double stillS = 0.30;
    public int retries = 1;

    private State state = State.BLOCKED;
    private double stateT = 0, retractT = Double.NaN, kickT = Double.NaN, lastMoveT = 0, lastDipT = -1e9;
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

    /** driver released SHOOT / AUTO done: finish the volley and close */
    public void cancel() {
        cancelRequested = true;
    }

    /**
     * @param t             time (s)
     * @param shooterReady  flywheel within tolerance (ReadyGate)
     * @param dip           a flywheel dip (ball out) was detected this loop
     * @param backOffDone   the indexer reached the back-off position
     * @param kickerStill   kicker commanded 0 (no feedback: commanded state)
     * @param indexerStill  indexer encoder still
     * @param ballsLeft     balls still held (G407 count); 0 ends the volley
     */
    public void update(double t, boolean shooterReady, boolean dip, boolean backOffDone, boolean kickerStill,
                       boolean indexerStill, int ballsLeft) {
        if (!kickerStill || !indexerStill) {
            lastMoveT = t;
        }
        if (dip) {
            lastDipT = t;
        }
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
                    enter(State.CLOSING, t);
                } else if (backOffDone || t - stateT >= backOffTimeoutS) {
                    retractT = t;
                    enter(State.RETRACTING, t);
                }
                break;
            case RETRACTING:
                if (cancelRequested) {
                    enter(State.CLOSING, t);
                } else if (shooterReady && t - retractT >= dwellS) {
                    kickT = t;
                    enter(State.FEEDING, t);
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
                        enter(State.FAULT, t);
                    } else {
                        retractT = t;                       // RETRACT again, dwell again
                        enter(State.RETRACTING, t);
                    }
                }
                break;
            case CLOSING:
                if (t - lastMoveT >= stillS && t - lastDipT >= stillS) {
                    cancelRequested = false;
                    requested = false;
                    enter(State.BLOCKED, t);
                }
                break;
            case FAULT:
                requested = false;
                break;
            default:
                break;
        }
        // outputs
        retract = state == State.RETRACTING || state == State.FEEDING;
        kicker = state == State.FEEDING && shooterReady;
        if (state == State.BACK_OFF) {
            indexer = IndexerCmd.BACK_OFF;
        } else if (kicker) {
            indexer = IndexerCmd.FEED;
        } else {
            indexer = IndexerCmd.HOLD;
        }
        // CLOSING keeps the blocker RETRACTED until everything is still (never close on a moving ball)
        if (state == State.CLOSING) {
            retract = true;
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
    }
}
