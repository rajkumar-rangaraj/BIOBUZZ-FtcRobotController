package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

/**
 * The v17 blocker rules (BioBuzzBot2 docs/SOFTWARE_PLAN.md items 1-7, BLOCKER_V17_PROPOSAL.md) as ONE supervisor on
 * top of a TeleOp brain's outputs (RED / BLUE {@link DriverMapLogic}, MANUAL {@link ManualLogic}): the brain still says
 * WHEN it wants the blocker open / the kicker / the indexer; this class decides what really goes out. Used ONLY with
 * {@link LR1Config#BLOCKER_V17} = true (the OpModes call {@link #apply} after the brain); with the flag off nothing
 * here runs. Pure Java (unit tested).
 * <ul>
 *   <li>item 3: an open request first backs the stack off {@link LR1Config#INDEXER_BACKOFF_TICKS} with the KICKER OFF
 *       (unless the brain already did), then RETRACT - never RETRACT while the kicker runs or the indexer pushes; the
 *       kicker is off whenever the blocker is not RETRACTED.</li>
 * </ul>
 */
public class BlockerV17 {
    public enum State { CLOSED, BACK_OFF, RETRACTING, OPEN, FAULT }

    /** what the OpMode measured this loop (fill every field every loop) */
    public static final class Sense {
        public double t;
        /** indexer encoder ticks / speed (ticks/s) / the last current read (A; NaN = not read) */
        public double idxTicks = Double.NaN, idxVel = Double.NaN, idxAmps = Double.NaN;
        /** flywheel speed now and the target the OpMode commands (RPM) */
        public double rpm = Double.NaN, targetRpm = 0;
        /** "blockerSwitch" configured (then {@link #switchPressed}: true / false; null = read failed / lost) */
        public boolean switchPresent;
        public Boolean switchPressed;
        /** Y pressed this loop (an edge): clears a v17 FAULT */
        public boolean yPressed;
    }

    /** the back-off must reach its ticks within this (s), else FAULT (the blocker never opens) */
    public double backOffTimeoutS = LR1Config.BLOCKER_BACKOFF_TIMEOUT_S;
    public double backOffTicks = LR1Config.INDEXER_BACKOFF_TICKS;
    public double backOffPower = LR1Config.INDEXER_BACKOFF_POWER;
    /** RETRACTING -> OPEN after this (s) */
    public double dwellS = LR1Config.BLOCKER_DWELL_S;

    private State state = State.CLOSED;
    private double stateT = 0, fwdMaxTicks = Double.NaN, lastKicker = 0, lastIndexer = 0, retractT = Double.NaN;
    private String fault = null, note = "";

    /** Rewrites this loop's outputs (blockerRetract, kicker, indexer, readIndexerAmps, warnings, rumble) in place. */
    public void apply(Sense in, TeleOpLogic.Outputs o) {
        double t = in.t, idxTicks = in.idxTicks;
        if (in.yPressed) {
            clearFault(t);
        }
        boolean want = o.blockerRetract;
        double kick = o.kicker, idx = o.indexer;
        // the highest position since the last forward command: a back-off is measured from it
        if (lastIndexer > 0 || Double.isNaN(fwdMaxTicks) || (Double.isFinite(idxTicks) && idxTicks > fwdMaxTicks)) {
            fwdMaxTicks = idxTicks;
        }
        if (state != State.FAULT && !want) {
            enter(State.CLOSED, t);
        }
        if (state == State.CLOSED && want) {
            // never RETRACT while the kicker runs or the indexer pushes; back off first unless already backed off
            if (backedOff(idxTicks) && lastKicker == 0 && lastIndexer <= 0) {
                startRetract(t);
            } else {
                enter(State.BACK_OFF, t);
            }
        }
        if (state == State.BACK_OFF) {
            idx = -backOffPower;
            if (backedOff(idxTicks)) {
                idx = 0;
                startRetract(t);
            } else if (t - stateT > backOffTimeoutS) {
                fault(t, "BLOCKER BACK-OFF? the stack did not back off " + (int) backOffTicks
                        + " ticks - blocker kept shut (Y clears)", o);
            }
        }
        if (state == State.RETRACTING) {
            idx = 0;                                        // nothing moves while the pin travels
            if (t - retractT >= dwellS) {
                enter(State.OPEN, t);
            }
        }
        if (state == State.FAULT) {
            idx = 0;                                        // HOLD
        }
        if (state != State.OPEN) {
            kick = 0;                                       // the kicker runs only with the blocker RETRACTED
        }
        o.blockerRetract = state == State.RETRACTING || state == State.OPEN
                || (state == State.FAULT && !Double.isNaN(retractT));   // FAULT: the pin stays where it was sent
        o.kicker = kick;
        o.indexer = idx;
        o.readIndexerAmps = o.readIndexerAmps || idx != 0;
        if (fault != null) {
            o.warnings.add(fault);
        }
        lastKicker = kick;
        lastIndexer = idx;
    }

    /** Y: clear a v17 FAULT (the brain's request decides again from the next loop) */
    public void clearFault(double t) {
        if (state == State.FAULT) {
            fault = null;
            retractT = Double.NaN;
            enter(State.CLOSED, t);
        }
    }

    private boolean backedOff(double ticks) {
        return Double.isFinite(ticks) && Double.isFinite(fwdMaxTicks) && fwdMaxTicks - ticks >= backOffTicks;
    }

    private void startRetract(double t) {
        retractT = t;
        enter(State.RETRACTING, t);
    }

    private void fault(double t, String why, TeleOpLogic.Outputs o) {
        fault = why;
        o.rumbleMs = Math.max(o.rumbleMs, 500);
        enter(State.FAULT, t);
    }

    private void enter(State s, double t) {
        if (s != state) {
            state = s;
            stateT = t;
            if (s == State.CLOSED) {
                retractT = Double.NaN;
            }
        }
    }

    public State state() {
        return state;
    }

    /** the v17 fault text (null = none) */
    public String fault() {
        return fault;
    }

    /** short status for the screen */
    public String status() {
        return state + (fault != null ? " - " + fault : note.isEmpty() ? "" : " - " + note);
    }
}
