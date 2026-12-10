package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * The drop gate's "fire" sequence for the web shooting tests (10 Dec). Pure Java (unit tested).
 * <ul>
 *   <li>LOCKED: gate locked, collector + kicker on, indexer at its (low) HOLD power (the OpMode stops it once the
 *       stack is packed against the gate).</li>
 *   <li>FIRE -&gt; WAIT_SPEED (gives up after {@link #waitSpeedMaxS}) -&gt; BACKOFF: indexer reverses briefly so the
 *       stack is not pressed on the gate ({@link #backoffS}) -&gt; OPEN: the gate unlocks, indexer off; once the gate
 *       has arrived the indexer feeds for {@link #openS}.</li>
 *   <li>STOPPING: indexer off, kicker still on (clears the last ball), gate open, until the feed is seen still for
 *       {@link #stopS}. If it never goes still, the gate stays open.</li>
 *   <li>COAST: kicker off too, gate STILL OPEN for {@link #coastS} (the kicker has no encoder: the blocker never moves
 *       on a moving kicker). CLOSING: gate locks, everything off, settle {@link #settleS}, then LOCKED.</li>
 *   <li>{@link #startClosed}: the OpMode's first state - the gate may have been left open, so nothing pushes until
 *       the lock has settled.</li>
 * </ul>
 */
public class ShotWindow {
    public enum State { LOCKED, WAIT_SPEED, BACKOFF, OPEN, STOPPING, COAST, CLOSING }

    /** feed time with the gate open (s); 4 balls take about 1.2 s */
    public double openS = 2.0;
    /** indexer reverse before the gate unlocks (s) */
    public double backoffS = 0.12;
    /** the feed must be still this long before the kicker stops (s) */
    public double stopS = 0.35;
    /** kicker off, gate still open (s) */
    public double coastS = 0.35;
    /** after the lock write, before the indexer pushes again (s) */
    public double settleS = 0.30;
    /** FIRE gives up when the flywheel is not at speed within this (s) */
    public double waitSpeedMaxS = 4.0;
    /** STOPPING longer than this: warn (the gate stays open) */
    public double stuckWarnS = 2.0;

    private State state = State.LOCKED;
    private double since = 0, openedAt = Double.NaN, stillSince = Double.NaN;
    private int volleys = 0;
    private boolean countClose = false;
    private String message = "locked";

    public State state() {
        return state;
    }

    public int volleys() {
        return volleys;
    }

    public String message() {
        return message;
    }

    /** START: lock first, nothing pushes until it settled */
    public void startClosed(double t) {
        go(State.CLOSING, t, "START: gate locking");
        countClose = false;
    }

    /** request one volley; ignored unless LOCKED */
    public boolean fire(double t) {
        if (state != State.LOCKED) {
            message = "FIRE ignored: " + state;
            return false;
        }
        go(State.WAIT_SPEED, t, "FIRE: waiting for the flywheel to be at speed");
        return true;
    }

    /** stop the volley now (the gate still closes only on a still feed and a stopped kicker) */
    public void abort(double t, String why) {
        if (state == State.WAIT_SPEED || state == State.BACKOFF) {
            go(State.LOCKED, t, "aborted, gate never opened: " + why);
        } else if (state == State.OPEN) {
            go(State.STOPPING, t, "aborted (" + why + "): feed stopping, gate closes once still");
        }
    }

    /** a volley is running (FIRE .. LOCKED again) */
    public boolean busy() {
        return state != State.LOCKED;
    }

    /**
     * @param atSpeed     flywheel at its target speed
     * @param gateArrived the gate has reached the position commanded last
     * @param feedStill   the indexer encoder reads still now (a failed read is NOT still)
     */
    public void update(double t, boolean atSpeed, boolean gateArrived, boolean feedStill) {
        switch (state) {
            case WAIT_SPEED:
                if (atSpeed) {
                    go(State.BACKOFF, t, "BACKOFF: indexer back off the gate");
                } else if (t - since > waitSpeedMaxS) {
                    go(State.LOCKED, t, "FIRE cancelled: flywheel not at speed in " + (int) waitSpeedMaxS + " s");
                }
                break;
            case BACKOFF:
                if (t - since >= backoffS) {
                    go(State.OPEN, t, "OPEN: gate unlocking");
                    openedAt = Double.NaN;
                }
                break;
            case OPEN:
                if (Double.isNaN(openedAt) && gateArrived) {
                    openedAt = t;
                    message = "OPEN: feeding";
                }
                if (!Double.isNaN(openedAt) && t - openedAt >= openS) {
                    go(State.STOPPING, t, "STOPPING: feed off, gate closes once still");
                }
                break;
            case STOPPING:
                if (!feedStill) {
                    stillSince = Double.NaN;
                } else if (Double.isNaN(stillSince)) {
                    stillSince = t;
                }
                if (!Double.isNaN(stillSince) && t - stillSince >= stopS) {
                    go(State.COAST, t, "COAST: kicker off, gate still open");
                } else if (t - since > stuckWarnS) {
                    message = "GATE HELD OPEN: the feed is still moving";
                }
                break;
            case COAST:
                if (!feedStill) {
                    go(State.STOPPING, t, "STOPPING: the feed moved again");
                } else if (t - since >= coastS) {
                    go(State.CLOSING, t, "CLOSING: gate locking");
                    countClose = true;
                }
                break;
            case CLOSING:
                if (gateArrived && t - since >= settleS) {
                    if (countClose) {
                        volleys++;
                    }
                    go(State.LOCKED, t, countClose ? "locked (volley " + volleys + " done)" : "locked");
                }
                break;
            default:
                break;
        }
    }

    private void go(State s, double t, String why) {
        state = s;
        since = t;
        stillSince = Double.NaN;
        message = why;
    }

    /** gate command: true = unlock */
    public boolean gateOpen() {
        return state == State.OPEN || state == State.STOPPING || state == State.COAST;
    }

    /** indexer at the FEED power (gate open and arrived) */
    public boolean feeding() {
        return state == State.OPEN && !Double.isNaN(openedAt);
    }

    /** indexer briefly in reverse (gate still locked) */
    public boolean backingOff() {
        return state == State.BACKOFF;
    }

    /** indexer at the HOLD power (gate locked and settled) */
    public boolean holding() {
        return state == State.LOCKED || state == State.WAIT_SPEED;
    }

    /** kicker on (off from COAST until LOCKED) */
    public boolean kickerOn() {
        return state != State.COAST && state != State.CLOSING;
    }
}
