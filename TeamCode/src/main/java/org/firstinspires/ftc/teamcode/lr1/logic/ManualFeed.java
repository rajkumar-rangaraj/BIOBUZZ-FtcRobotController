package org.firstinspires.ftc.teamcode.lr1.logic;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

/**
 * Backup (manual) TeleOp feed sequence: SHOOT -> indexer backs off the stack -> blocker RETRACT -> dwell ->
 * indexer feeds while the flywheel is up to speed. SHOOT off -> feed stops at once, the blocker closes once
 * kicker and indexer have been still for {@link #CLOSE_S}. No ball counting, no aim / pose checks. Pure Java.
 * 11 Dec: {@link #holdToShoot} (MANUAL uses it, as the ShootRig the team tested 10 Dec): SHOOT held = gate OPEN, feed +
 * kicker after {@link #OPEN_DELAY_S} (no back-off, no dwell); released = feed + kicker 0 at once, LOCK once still or
 * after {@link #HOLD_CLOSE_MAX_S}. ManualLogic owns the real kicker command (only in FEED with the gate open);
 * {@link #kicker} is only this sequence's own view.
 */
public class ManualFeed {
    public enum State { IDLE, BACKOFF, OPEN, FEED, CLOSING }

    public static final double BACKOFF_S = 0.15, DWELL_S = 0.40, CLOSE_S = 0.30;
    /**
     * Hold-to-shoot, review round 1 (11 Dec): after the UNLOCK command indexer + kicker stay 0 this long, so they never
     * push the stack onto a lock that is still travelling out (the lock pressure broke LR83 once).
     * TODO(bench-verify): the measured 60 -> 0 deg swing was fast; check with "LR1 Shoot Test (web)" / a slow-motion video
     */
    public static final double OPEN_DELAY_S = 0.12;
    /**
     * Hold-to-shoot, review round 1: every exit (release, B, fault, flywheel off) stops indexer + kicker at once and keeps
     * the gate OPEN until a NEW indexer sample reads still (|v| < 45 t/s) or this long after the real zero write, then
     * LOCKs (no pinch on a coasting stack, never hangs open)
     */
    public static final double HOLD_CLOSE_MAX_S = 0.15;
    /**
     * Review round 2: the kicker has no feedback - the LOCK waits at least this long for its coast, counted (review round
     * 3) from the FIRST ZERO kicker write after it was powered (the release / B / fault / LB-pause loop's write, stamped
     * with a fresh clock in {@link #feedWritten}) - still capped by {@link #HOLD_CLOSE_MAX_S}. TODO(bench-verify): film the kicker stopping after RB release
     */
    public static final double KICKER_COAST_S = 0.10;

    /** 11 Dec: feed 0.8 -> 0.9 (ShootRig INDEXER_FEED_POWER, team) */
    public double feedPower = 0.9, backoffPower = 0.2, kickerPower = 1.0;
    /**
     * 11 Dec, hold-to-shoot: SHOOT held = gate open (OPEN), after {@link #OPEN_DELAY_S} FEED (feed + kicker while the
     * flywheel is ok); released = CLOSING with feed + kicker 0 at once, LOCK once still or after
     * {@link #HOLD_CLOSE_MAX_S}; shoot again while closing = FEED (the gate never left open). false = the old sequence
     */
    public boolean holdToShoot = false;
    /** hold-to-shoot CLOSING: the sample time when it started (only a LATER sample may prove the stack still) */
    private double holdCloseSampleT = Double.NaN;
    /**
     * CLOSING: the blocker closes once the feed has been still CLOSE_S; 11 Dec: CLOSING never lasts longer than this
     * (from the real zero write) - past it the gate LOCKs anyway and {@link #closeCapped()} reports it (before, a feed
     * read as moving - a noisy encoder - held the gate open for good, only warning)
     */
    public double closeMaxS = LR1Config.GATE_CLOSING_CAP_S;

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
        if (s != State.IDLE) {
            closeCapped = false;
        }
        state = s;
        since = t;
    }

    private boolean stopPending = false, closeCapped = false;

    /** 11 Dec: the last close was forced by the {@link #closeMaxS} cap (the feed still read moving); cleared by SHOOT */
    public boolean closeCapped() {
        return closeCapped;
    }

    /**
     * The OpMode wrote the (zero) kicker + indexer power for the loop that started CLOSING at {@code tWrite} (same
     * clock, read AFTER the motor writes): the still and the close-limit timers count from that real write, so a slow
     * write cannot shorten them (as ManualLogic.blockerWritten for the settle).
     */
    public void feedWritten(double tWrite) {
        if (kickerOffPending) {
            kickerOffT = Math.max(kickerOffT, tWrite);      // review round 3: the coast counts from the real ZERO write
            kickerOffPending = false;
        }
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
     *                   blocker out until it has been still for CLOSE_S, at most closeMaxS (11 Dec cap: then it LOCKs
     *                   and sets {@link #closeCapped()})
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
        if (holdToShoot) {
            holdUpdate(t, ts, shootHeld, flywheelOk, feedMoving);
            return;
        }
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
                    // moving one) to the newest sample, and not before the real zero write; 11 Dec: past closeMaxS
                    // (from the real zero write) the gate LOCKs anyway - indexer + kicker have been 0 all along
                    boolean stillEnough = !Double.isNaN(stillSince)
                            && ts - Math.max(stillSince, since) >= CLOSE_S - 1e-9;
                    if (stillEnough && sampleFresh(ts)) {
                        go(State.IDLE, t);
                    } else if (t - closingT0 >= closeMaxS - 1e-9) {
                        go(State.IDLE, t);
                        closeCapped = true;
                    }
                }
                break;
        }
        indexer = state == State.BACKOFF ? -backoffPower : state == State.FEED && flywheelOk ? feedPower : 0;
        kicker = state == State.FEED && flywheelOk ? kickerPower : 0;
        blockerRetract = state == State.OPEN || state == State.FEED || state == State.CLOSING;
    }

    /** hold-to-shoot (review round 1): OPEN (delay) -> FEED; any exit -> CLOSING (feed 0, gate open) -> LOCK when still */
    private void holdUpdate(double t, double ts, boolean shootHeld, boolean flywheelOk, boolean feedMoving) {
        switch (state) {
            case IDLE:
                if (shootHeld) {
                    go(State.OPEN, t);                      // UNLOCK now, feed + kicker wait OPEN_DELAY_S
                    openT = t;                              // provisional: unlockWritten moves it to the real write
                    unlockPending = true;
                }
                break;
            case OPEN:
                if (!shootHeld) {
                    goHoldClosing(t, ts);
                } else if (t - openT >= OPEN_DELAY_S - 1e-9) {
                    go(State.FEED, t);
                }
                break;
            case FEED:
                if (!shootHeld) {
                    goHoldClosing(t, ts);
                }
                break;
            case CLOSING:
                if (shootHeld) {
                    // the gate never left open; review round 2: feed only once the FIRST unlock has had its travel
                    // allowance (a tap, release, re-press within OPEN_DELAY_S waits for the rest of it in OPEN)
                    go(t - openT >= OPEN_DELAY_S - 1e-9 ? State.FEED : State.OPEN, t);
                } else {
                    boolean newStill = !feedMoving && ts > holdCloseSampleT && sampleFresh(ts);
                    // review round 2 / 3: and the kicker (no feedback) has coasted KICKER_COAST_S since its first zero
                    // write; HOLD_CLOSE_MAX_S caps it all
                    boolean kickerCoasted = !kickerPowered
                            && (Double.isNaN(kickerOffT) || t - kickerOffT >= KICKER_COAST_S - 1e-9);
                    if ((newStill && kickerCoasted) || t - closingT0 >= HOLD_CLOSE_MAX_S - 1e-9) {
                        go(State.IDLE, t);                  // LOCK
                    }
                }
                break;
            default:
                go(State.IDLE, t);
                break;
        }
        indexer = state == State.FEED && flywheelOk ? feedPower : 0;
        kicker = state == State.FEED && flywheelOk ? kickerPower : 0;
        blockerRetract = state != State.IDLE;
        if (kicker > 0) {
            kickerPowered = true;
            kickerOffT = Double.NaN;
            kickerOffPending = false;
        } else if (kickerPowered) {
            kickerPowered = false;                          // the first zero after power (release / B / fault / LB)
            kickerOffT = t;                                 // provisional: feedWritten moves it to the real write
            kickerOffPending = true;
        }
    }

    /**
     * Review round 2: the OpMode wrote the UNLOCK at {@code tWrite} (fresh clock right after the servo write, same clock
     * as Inputs.t): the OPEN_DELAY_S travel allowance counts from that real write, so a slow loop cannot shorten it.
     */
    public void unlockWritten(double tWrite) {
        if (unlockPending) {
            openT = Math.max(openT, tWrite);
            unlockPending = false;
        }
    }

    /** hold-to-shoot: when the FIRST unlock of this open period was commanded / really written (NaN = locked) */
    private double openT = Double.NaN, kickerOffT = Double.NaN;
    /** hold-to-shoot: the kicker is powered (this sequence's view); its coast starts at the first zero write after it */
    private boolean unlockPending = false, kickerPowered = false, kickerOffPending = false;

    private void goHoldClosing(double t, double ts) {
        go(State.CLOSING, t);
        holdCloseSampleT = ts;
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
