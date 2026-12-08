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
 *   <li>item 6: RETRACTED must be CONFIRMED before the kicker or a forward feed: with the optional "blockerSwitch" a
 *       FRESH pressed transition after this RETRACT command (released first); a timeout = FAULT, a lost / unpressed
 *       switch while open inhibits both. Without the switch: RETRACT commanded >= {@link #confirmS} ago AND the
 *       back-off finished at < {@link #backOffMaxA}; then at most ONE {@link #proofKickS} kick and no forward feed
 *       until the flywheel dip proves the pin is out.</li>
 *   <li>item 4: no dip within the proof kick ({@link #proofKickS} without the switch, {@link #firstDipS} with it) =
 *       failed retract: kicker + indexer stop, never fire again in this volley, ONE new back-off with RETRACT
 *       re-commanded, then "BLOCKER?" + rumble and HOLD (nothing moves) until Y; after Y the brain must close (end
 *       the volley) before a new open. NOTE: a volley with no ball at the kicker also gets no dip (Y clears it).</li>
 *   <li>item 5: with the blocker shut (ball 1 may be held on the stop) a forward push is cut at {@link #heldCapA}
 *       (about 22 N on the REX) and rests {@link #capRestS}; the 4 A MotorGuard cut stays for everything else.</li>
 *   <li>item 1: ENCODER-limited loading of ball 1: once its nip entry is seen (with the stack known EMPTY) the stop
 *       position is computed ({@link #nipToStopMm}) and a store push stops {@link #stopMarginMm} before it; only a
 *       NEW push goes on (then under the 3 A cap).</li>
 *   <li>item 2: the ball count takes only the shaft-0 nip edge (CurrentStepDetector: current step + speed dip) and
 *       IGNORES a current spike inside the last {@link #contactZoneMm} before the computed stop (ball 1 touching the
 *       REX at the end of a loading move is not a ball IN).</li>
 * </ul>
 */
public class BlockerV17 {
    public enum State { CLOSED, BACK_OFF, RETRACTING, OPEN, RETRY_BACK_OFF, FAULT }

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
        /** the brain says the stack is EMPTY now (STACK EMPTY): the ball count starts again from 0 */
        public boolean stackEmpty;
    }

    /** the back-off must reach its ticks within this (s), else FAULT (the blocker never opens) */
    public double backOffTimeoutS = LR1Config.BLOCKER_BACKOFF_TIMEOUT_S;
    public double backOffTicks = LR1Config.INDEXER_BACKOFF_TICKS;
    public double backOffPower = LR1Config.INDEXER_BACKOFF_POWER;
    /** no switch: RETRACT commanded this long ago (s) ... */
    public double confirmS = 0.75;
    /** ... AND the back-off move finished below this current (A) */
    public double backOffMaxA = 1.0;
    /** no switch: before the first dip the kicker may run this long in total (s), the indexer not forward at all */
    public double proofKickS = 0.15;
    /** forward indexer current cap while ball 1 may be held at the shut blocker (A) and the rest after a cut (s) */
    public double heldCapA = 3.0, capRestS = 0.3;
    private double capT = Double.NaN;
    /** shaft-0 nip to ball 1 touching the REX stop, along the stack (mm). VERIFY on the robot (placeholder: the
     * TeleOp's nip -> kicker path, nipToKickerPitches x ballPitchMm) */
    public double nipToStopMm;
    public double stopMarginMm = 3.0, contactZoneMm = 5.0;
    public double ticksPerMm;
    private final org.firstinspires.ftc.teamcode.lr1.logic.CurrentStepDetector nip =
            new org.firstinspires.ftc.teamcode.lr1.logic.CurrentStepDetector();
    /** balls counted IN since the stack was known empty (-1 = unknown, e.g. preloads) */
    private int balls = -1;
    /** ball 1's hold point (stop - margin) in indexer ticks (NaN = unknown) */
    private double holdTicks = Double.NaN;
    private boolean holdReached = false;
    private double lastBrainIdx = 0;

    public BlockerV17() {
        this(new TeleOpConfig());
    }

    public BlockerV17(TeleOpConfig cfg) {
        nipToStopMm = cfg.nipToKickerPitches * cfg.ballPitchMm;
        ticksPerMm = cfg.indexerTicksPerMm;
    }

    /** with the switch: the first kick must give a dip within this much kicker-running time (s) */
    public double firstDipS = 0.40;
    /** RETRACTED not confirmed within this (s) of the RETRACT command = FAULT (switch or time + current) */
    public double confirmTimeoutS = 1.5;
    private final org.firstinspires.ftc.teamcode.lr1.logic.DipDetector dips =
            new org.firstinspires.ftc.teamcode.lr1.logic.DipDetector();
    private double lastT = Double.NaN, backOffAmps = Double.NaN, kickRunS = 0;
    private boolean swArmed = false, proven = false, viaSwitch = false, waitClose = false;
    private double retryFromTicks = Double.NaN;

    private State state = State.CLOSED;
    private double stateT = 0, fwdMaxTicks = Double.NaN, lastKicker = 0, lastIndexer = 0, retractT = Double.NaN;
    private String fault = null, note = "";

    /** Rewrites this loop's outputs (blockerRetract, kicker, indexer, readIndexerAmps, warnings, rumble) in place. */
    public void apply(Sense in, TeleOpLogic.Outputs o) {
        double t = in.t, idxTicks = in.idxTicks;
        double dt = Double.isNaN(lastT) ? 0 : Math.max(0, t - lastT);
        lastT = t;
        if (in.yPressed) {
            clearFault(t);
        }
        // the back-off current: the last reading taken while the indexer went in REVERSE (reset by a forward move)
        if (lastIndexer > 0) {
            backOffAmps = Double.NaN;
        } else if (lastIndexer < 0 && Double.isFinite(in.idxAmps)) {
            backOffAmps = in.idxAmps;
        }
        boolean dip = dips.update(t, in.rpm, lastKicker != 0, in.targetRpm > 0 ? in.targetRpm : Double.NaN)
                && in.targetRpm > 0;
        if (lastKicker != 0) {
            kickRunS += dt;
        }
        boolean want = o.blockerRetract;
        double kick = o.kicker, idx = o.indexer;
        // the highest position since the last forward command: a back-off is measured from it
        if (lastIndexer > 0 || Double.isNaN(fwdMaxTicks) || (Double.isFinite(idxTicks) && idxTicks > fwdMaxTicks)) {
            fwdMaxTicks = idxTicks;
        }
        if (state != State.FAULT && !want) {
            enter(State.CLOSED, t);
            waitClose = false;                              // the brain closed: a new volley may open again
        }
        if (in.stackEmpty) {
            balls = 0;
            holdTicks = Double.NaN;
        }
        boolean newPush = idx > 0 && !(lastBrainIdx > 0);
        lastBrainIdx = idx;
        if (state == State.CLOSED && lastIndexer > 0 && Double.isFinite(in.idxAmps)
                && nip.update(t, in.idxAmps, Math.abs(in.idxVel))) {
            // item 2: a spike right at the computed stop is ball 1 touching the REX, not a ball IN
            boolean atStop = Double.isFinite(holdTicks) && Double.isFinite(idxTicks)
                    && idxTicks >= holdTicks + stopMarginMm * ticksPerMm - contactZoneMm * ticksPerMm;
            if (!atStop && balls >= 0) {
                if (balls == 0 && Double.isFinite(idxTicks)) {
                    holdTicks = idxTicks + (nipToStopMm - stopMarginMm) * ticksPerMm;   // item 1: ball 1's stop
                    holdReached = false;
                }
                balls++;
            }
        }
        if (state == State.CLOSED && idx > 0 && Double.isFinite(holdTicks) && Double.isFinite(idxTicks)) {
            // item 1: the loading move stops 3 mm before the computed contact; a NEW push goes on (3 A cap)
            if (newPush && holdReached) {
                holdTicks = Double.NaN;                     // pressing on deliberately: the 3 A cap guards it
            } else if (idxTicks >= holdTicks) {
                holdReached = true;
                idx = 0;
                note = "ball 1 at the stop (encoder) - press RB again to pack the rest";
            }
        }
        if (state == State.CLOSED && idx > 0) {
            // item 5: ball 1 may sit on the stop - every forward push is read and cut at 3 A
            if (lastIndexer > 0 && Double.isFinite(in.idxAmps) && in.idxAmps >= heldCapA) {
                capT = t;
            }
            if (Double.isFinite(capT) && t - capT < capRestS) {
                idx = 0;
                note = String.format(java.util.Locale.US, "indexer %.0f A cap: ball 1 on the stop - rests", heldCapA);
            }
        }
        if (state == State.CLOSED && want && !waitClose) {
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
            if (in.switchPresent) {
                if (Boolean.FALSE.equals(in.switchPressed)) {
                    swArmed = true;                         // released after the command: a press now is FRESH
                } else if (Boolean.TRUE.equals(in.switchPressed) && swArmed) {
                    viaSwitch = true;
                    enter(State.OPEN, t);
                }
            } else if (t - retractT >= confirmS && Double.isFinite(backOffAmps) && backOffAmps < backOffMaxA) {
                viaSwitch = false;
                enter(State.OPEN, t);
            }
            if (state == State.RETRACTING && t - retractT > confirmTimeoutS) {
                fault(t, in.switchPresent ? "BLOCKER? no fresh RETRACTED switch press (timeout / lost signal) - Y"
                        + " clears" : "BLOCKER? RETRACT not proven (back-off current " + (Double.isFinite(backOffAmps)
                        ? String.format(java.util.Locale.US, "%.1f A", backOffAmps) : "not read") + ") - Y clears", o);
            }
        }
        if (state == State.OPEN) {
            if (dip) {
                proven = true;                              // a ball went out: the pin is out of the way
                if (balls > 0) {
                    balls--;
                }
                holdTicks = Double.NaN;                     // the next top ball's place is not known
            }
            if (viaSwitch && !Boolean.TRUE.equals(in.switchPressed)) {
                kick = 0;                                   // switch lost / released while open: inhibit
                idx = Math.min(0, idx);
                note = "RETRACTED switch lost - kicker + feed held";
            } else if (!viaSwitch && !proven) {
                idx = Math.min(0, idx);                     // no feed until the dip proves the pin is out
                if (kickRunS >= proofKickS) {
                    kick = 0;                               // at most ONE short kick into a maybe-jammed pin
                }
            } else {
                note = "";
            }
            // item 4: the proof kick gave no dip = failed retract - stop, one new back-off, re-RETRACT, then HOLD
            if (!proven && kickRunS >= (viaSwitch ? firstDipS : proofKickS)) {
                kick = 0;
                idx = 0;
                retryFromTicks = idxTicks;
                o.rumbleMs = Math.max(o.rumbleMs, 300);
                note = "no dip after the kick: backing off, RETRACT again";
                enter(State.RETRY_BACK_OFF, t);
            }
        }
        if (state == State.RETRY_BACK_OFF) {
            kick = 0;
            idx = -backOffPower;
            boolean done = Double.isFinite(idxTicks) && Double.isFinite(retryFromTicks)
                    && retryFromTicks - idxTicks >= backOffTicks;
            if (done || t - stateT > backOffTimeoutS) {
                idx = 0;
                retractT = t;                               // RETRACT re-commanded once (the servo command stays)
                fault(t, "BLOCKER? no ball left after the kick - pin jammed? HOLD (Y clears; close with B / RB)", o);
                waitClose = true;
            }
        }
        if (state == State.FAULT) {
            idx = 0;                                        // HOLD
        }
        if (state != State.OPEN) {
            kick = 0;                                       // the kicker runs only with the blocker RETRACTED
        }
        o.blockerRetract = state == State.RETRACTING || state == State.OPEN || state == State.RETRY_BACK_OFF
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
        swArmed = false;
        proven = false;
        kickRunS = 0;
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

    /** balls counted in (-1 = unknown) */
    public int balls() {
        return balls;
    }

    /** ball 1's encoder hold point (NaN = unknown) */
    public double holdTicks() {
        return holdTicks;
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
