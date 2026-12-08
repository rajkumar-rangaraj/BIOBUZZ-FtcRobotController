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
    /** CLOSING: the blocker closes once the feed is still CLOSE_S, or this long after the close started at the latest */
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
        state = s;
        since = t;
    }

    private boolean stopPending = false;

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
     *                   blocker out until it has been still for CLOSE_S (at most closeMaxS after the close started -
     *                   a dead encoder cannot hold it open)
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
                    // still for CLOSE_S, or closeMaxS after the close started at the latest (a dead encoder)
                    if (t - since >= CLOSE_S - 1e-9 || t - closingT0 >= closeMaxS - 1e-9) {
                        go(State.IDLE, t);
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
