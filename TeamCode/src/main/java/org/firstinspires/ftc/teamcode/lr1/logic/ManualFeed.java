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

    /** CLOSING: two samples further apart than this = a stale reading, the still clock starts again (review 10 Dec) */
    public double stillMaxGapS = 0.10;
    /**
     * A FRESH clock (same clock as the sample times; null = none): the close re-checks the newest still sample's age
     * against it right at the decision - older than stillMaxGapS (a slow read after the bulk read) = no LOCK this
     * loop, the next fresh sample decides (review 10 Dec)
     */
    public java.util.function.DoubleSupplier now = null;

    private State state = State.IDLE;
    private double since = 0, closingT0 = 0;
    /** CLOSING: the first still sample of the current still run (NaN = moving / none yet) and the last sample time */
    private double stillSince = Double.NaN, lastSampleT = Double.NaN;

    /** outputs of the last update */
    public double indexer, kicker;
    public boolean blockerRetract;

    private void go(State s, double t) {
        if (s == State.CLOSING && state != State.CLOSING) {
            closingT0 = t;
            stopPending = true;
            stillSince = Double.NaN;
            lastSampleT = Double.NaN;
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
        if (restartPending && state == State.CLOSING) {
            since = Math.max(since, tWrite);                // the still window restarts at the real zero write
        }
        stopPending = false;
        restartPending = false;
    }

    private boolean restartPending = false;

    /**
     * CLOSING: power was just taken off the feed again (review 10 Dec: LB's held-open reverse released) - the still
     * run starts again and counts no earlier than this loop's zero-power write ({@link #feedWritten}); call it before
     * this loop's {@link #update}.
     */
    public void restartStill(double t) {
        if (state == State.CLOSING) {
            stillSince = Double.NaN;
            since = Math.max(since, t);                     // provisional until feedWritten
            restartPending = true;
        }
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
        update(t, shootHeld, flywheelOk, feedMoving, t);
    }

    /**
     * @param sampleT when the feed motion sample ({@code feedMoving}) was really acquired (same clock; review 10 Dec:
     *                a slow read between the loop start and the encoder read must not hide a stale gap); the still
     *                window and its stale-gap check run on these times. NaN = t
     */
    public void update(double t, boolean shootHeld, boolean flywheelOk, boolean feedMoving, double sampleT) {
        double ts = Double.isFinite(sampleT) ? sampleT : t;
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
                    trackStill(ts, feedMoving);
                } else if (in >= DWELL_S) {
                    go(State.FEED, t);
                }
                break;
            case FEED:
                if (!shootHeld) {
                    go(State.CLOSING, t);
                    trackStill(ts, feedMoving);
                }
                break;
            case CLOSING:
                if (shootHeld) {
                    go(State.OPEN, t);
                } else {
                    trackStill(ts, feedMoving);
                    // close only once still for CLOSE_S, counted from the first still sample (never from the last
                    // moving one) to the newest sample, and not before the real zero write; past closeMaxS the gate is
                    // HELD OPEN and reported - the close is retried every loop, indexer + kicker stay 0
                    boolean stillEnough = !Double.isNaN(stillSince)
                            && ts - Math.max(stillSince, since) >= CLOSE_S - 1e-9;
                    if (stillEnough && sampleFresh(ts)) {
                        go(State.IDLE, t);
                    } else if (!stillEnough && t - closingT0 >= closeMaxS - 1e-9) {
                        heldOpen = true;
                    }
                }
                break;
        }
        indexer = state == State.BACKOFF ? -backoffPower : state == State.FEED && flywheelOk ? feedPower : 0;
        kicker = state == State.FEED && flywheelOk ? kickerPower : 0;
        blockerRetract = state == State.OPEN || state == State.FEED || state == State.CLOSING;
    }

    /** the sample taken at {@code ts} is not older than stillMaxGapS by the fresh clock (no clock = fresh) */
    private boolean sampleFresh(double ts) {
        if (now == null) {
            return true;
        }
        double age = now.getAsDouble() - ts;
        return Double.isFinite(age) && age <= stillMaxGapS + 1e-9;
    }

    /** CLOSING: a moving sample ends the still run; a still sample starts one (or restarts it after a stale gap) */
    private void trackStill(double t, boolean feedMoving) {
        if (feedMoving) {
            stillSince = Double.NaN;
        } else if (Double.isNaN(stillSince) || !(t - lastSampleT <= stillMaxGapS + 1e-9)) {
            stillSince = t;
        }
        lastSampleT = t;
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
