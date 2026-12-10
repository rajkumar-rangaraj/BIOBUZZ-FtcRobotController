package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * Backup (manual) TeleOp feed sequence: SHOOT -> indexer backs off the stack -> blocker RETRACT -> dwell ->
 * indexer feeds while the flywheel is up to speed. SHOOT off -> feed stops at once, the blocker closes once
 * kicker and indexer have been still for {@link #CLOSE_S}. No ball counting, no aim / pose checks. Pure Java.
 * 7 Dec: ManualLogic latches SHOOT for a whole volley (RB tap = SHOOT ALL) and owns the kicker (it runs whenever the
 * flywheel is at speed, never in CLOSING); {@link #kicker} is only this sequence's own view.
 */
public class ManualFeed {
    public enum State { IDLE, BACKOFF, OPEN, FEED, CLOSING }

    public static final double BACKOFF_S = 0.15, DWELL_S = 0.40, CLOSE_S = 0.30;

    public double feedPower = 0.8, backoffPower = 0.2, kickerPower = 1.0;
    /**
     * CLOSING: the blocker closes only once the feed has been still CLOSE_S; still moving this long after the close
     * started = {@link #heldOpen()} (gate held open, reported; the close is retried every loop)
     */
    public double closeMaxS = 1.0;

    private State state = State.IDLE;
    private double since = 0, closingT0 = 0;

    /** outputs of the last update */
    public double indexer, kicker;
    public boolean blockerRetract;

    private void go(State s, double t) {
        if (s == State.CLOSING && state != State.CLOSING) {
            closingT0 = t;
            stopPending = true;
        }
        if (s != State.CLOSING) {
            heldOpen = false;
        }
        state = s;
        since = t;
    }

    private boolean stopPending = false, heldOpen = false;

    /** CLOSING longer than closeMaxS with the feed still moving: the gate is held OPEN (a fault to show) */
    public boolean heldOpen() {
        return heldOpen;
    }

    /**
     * The OpMode wrote the (zero) kicker + indexer power for the loop that started CLOSING at {@code tWrite} (same
     * clock, read AFTER the motor writes): the still and the close-limit timers count from that real write, so a slow
     * write cannot shorten them (as ManualLogic.blockerWritten for the settle).
     */
    public void feedWritten(double tWrite) {
        if (stopPending && state == State.CLOSING) {
            since = Math.max(since, tWrite);
            closingT0 = Math.max(closingT0, tWrite);
        }
        stopPending = false;
    }

    /**
     * @param shootHeld  driver holds SHOOT
     * @param flywheelOk flywheel on and at speed (feeding pauses while false)
     */
    public void update(double t, boolean shootHeld, boolean flywheelOk) {
        update(t, shootHeld, flywheelOk, false);
    }

    /**
     * @param feedMoving the feed is still seen moving (a ball just left / the indexer encoder turns): CLOSING keeps the
     *                   blocker out until it has been still for CLOSE_S - never closed on a moving feed (a dead encoder
     *                   reads 0 = still; a feed that keeps moving holds it open and sets {@link #heldOpen()})
     */
    public void update(double t, boolean shootHeld, boolean flywheelOk, boolean feedMoving) {
        double in = t - since;
        switch (state) {
            case IDLE:
                if (shootHeld) {
                    go(State.BACKOFF, t);
                }
                break;
            case BACKOFF:
                if (!shootHeld) {
                    go(State.IDLE, t);
                } else if (in >= BACKOFF_S) {
                    go(State.OPEN, t);
                }
                break;
            case OPEN:
                if (!shootHeld) {
                    go(State.CLOSING, t);
                } else if (in >= DWELL_S) {
                    go(State.FEED, t);
                }
                break;
            case FEED:
                if (!shootHeld) {
                    go(State.CLOSING, t);
                }
                break;
            case CLOSING:
                if (shootHeld) {
                    go(State.OPEN, t);
                } else {
                    if (feedMoving) {
                        since = t;                          // still moving: the still clock starts again
                    }
                    // close only once still for CLOSE_S (review 10 Dec: never on a moving feed); past closeMaxS the
                    // gate is HELD OPEN and reported - the close is retried every loop, indexer + kicker stay 0
                    if (t - since >= CLOSE_S - 1e-9) {
                        go(State.IDLE, t);
                    } else if (t - closingT0 >= closeMaxS - 1e-9) {
                        heldOpen = true;
                    }
                }
                break;
        }
        indexer = state == State.BACKOFF ? -backoffPower : state == State.FEED && flywheelOk ? feedPower : 0;
        kicker = state == State.FEED && flywheelOk ? kickerPower : 0;
        blockerRetract = state == State.OPEN || state == State.FEED || state == State.CLOSING;
    }

    /** BACK / fault: everything off, blocker BLOCK at once */
    public void abort(double t) {
        go(State.IDLE, t);
        indexer = 0;
        kicker = 0;
        blockerRetract = false;
    }

    public State state() {
        return state;
    }
}
