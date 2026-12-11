package org.firstinspires.ftc.teamcode.lr1.auto;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.MecanumMix;
import org.firstinspires.ftc.teamcode.lr1.teleop.ManualLogic;
import org.firstinspires.ftc.teamcode.lr1.teleop.ScoopControl;
import org.firstinspires.ftc.teamcode.lr1.teleop.TeleOpConfig;

import java.util.Locale;

/**
 * FLOWER collect sequence (11 Dec, coach: the scoop now has hard stops top and bottom). Pure Java, unit tested; used by
 * the AUTO "LR1 COLLECT FLOWER + PARK" and the TeleOp "LR1 Scoop Flower".
 *
 * <p>AUTO collect ({@link #startAuto}), from the DEPLOY STATION in front of a FLOWER (robot square to it, scoop clear):
 * <ol>
 *   <li>SETTLE: drive 0 until the robot is still (max {@link #STILL_WAIT_S}, else refused);</li>
 *   <li>DEPLOY: scoop DOWN (its PWM goes off {@link LR1Config#SCOOP_PWM_OFF_S} later: it rests on the bottom stop);
 *       rollers + indexer OFF during the swing (as every TeleOp);</li>
 *   <li>IN: collector {@link #COLLECTOR_POWER} + indexer at the STORE power {@link #STORE_POWER} into the LOCKED gate
 *       (packed-stack rule: never a stall trip), creep {@link FlowerPlan#APPROACH_TO_CONTACT_IN} forward to the
 *       scoop's stop face on the FLOWER;</li>
 *   <li>WIGGLE: {@link #WIGGLE_CYCLES} x (back {@link #WIGGLE_BACK_IN}, in again), yaw 0 / +{@link #WIGGLE_YAW_DEG} /
 *       -{@link #WIGGLE_YAW_DEG} per cycle, then DWELL {@link #DWELL_S} on the FLOWER;</li>
 *   <li>BACK_OFF to the deploy station (collector + indexer still ON: a half-taken POLLEN keeps coming in);</li>
 *   <li>STOW: collector + indexer OFF, scoop UP, wait the swing -> DONE.</li>
 * </ol>
 * IN / WIGGLE / DWELL end early (-> BACK_OFF) at {@link #BALLS_FULL} balls counted (when a count is known), at
 * {@link #COLLECT_MAX_S} after IN began, or at the caller's deadline (AUTO: the 30 s budget). A stall-guard JAM of the
 * collector or the indexer = rollers + indexer 0 at once, BACK_OFF, STOW (fault shown). Pose lost {@link #POSE_LOST_S}
 * while it drives = drive 0, STOW in place. {@link #cancel} = drive 0 and STOW in place (the TeleOp's B / stick takeover).
 *
 * <p>MANUAL collect ({@link #startManual}, TeleOp): SETTLE, DEPLOY, then HOLD = collector + indexer ON while the DRIVER
 * drives ({@link Out#drive} null) until cancel / {@link #BALLS_FULL} / {@link #MANUAL_MAX_S} / a JAM, then STOW.
 *
 * <p>Every loop, in every state: kicker 0, flywheel 0, gate LOCKED ({@link Out}: constants, asserted by the tests).
 * The robot is held still (drive 0) whenever the scoop swings.
 */
public final class FlowerCollect {
    public enum State { IDLE, SETTLE, DEPLOY, IN, WIGGLE_BACK, WIGGLE_IN, DWELL, HOLD, BACK_OFF, STOW, DONE }

    // ---------------- tuning: every value TODO(robot tune) on a practice FLOWER ----------------

    /** collector (rollers) IN: MANUAL's RT collect power (proven on the robot) */
    public static final double COLLECTOR_POWER = ManualLogic.COLLECT_POWER;
    /** indexer IN while collecting = MANUAL's RB STORE power (0.4, into the LOCKED gate) - never the 0.9 shot feed */
    public static final double STORE_POWER = ManualLogic.PACK_POWER;
    /** TODO(robot tune): back-and-forth stroke (in) */
    public static final double WIGGLE_BACK_IN = 2.0;
    /** TODO(robot tune): number of back-and-forth cycles */
    public static final int WIGGLE_CYCLES = 3;
    /** TODO(robot tune): yaw of the 2nd / 3rd cycle (+ / -, deg) to reach the POLLEN at the FLOWER's sides */
    public static final double WIGGLE_YAW_DEG = 4.0;
    /** TODO(robot tune): pause on the FLOWER after the wiggle (s) */
    public static final double DWELL_S = 0.6;
    /** TODO(robot tune): IN + WIGGLE + DWELL end this long after IN began (s) */
    public static final double COLLECT_MAX_S = 6.0;
    /** TeleOp manual collect (X): ends by itself after this (s) */
    public static final double MANUAL_MAX_S = 20.0;
    /** balls held that end the collect (G407: never more than 4) */
    public static final int BALLS_FULL = 4;
    /**
     * TODO(robot tune): creep drive power (hub speed control: power = fraction of ~77 in/s top speed) - 0.15 = ~11.6
     * in/s, the 0.3 m/s the scoop was designed to meet the FLOWER at. Also the cap of the strafe correction.
     */
    public static final double CREEP_POWER = 0.15;
    public static final double TURN_POWER_MAX = 0.15;
    /** no wheel ever above this while the sequence drives (creep + a correction) */
    public static final double MAX_WHEEL_POWER = 0.25;
    /** TODO(robot tune): P gains (power per in / per deg) and the least power that still moves the robot */
    public static final double KP_IN = 0.05, KP_DEG = 0.01, MIN_POWER = 0.04;
    /** arrived: within this (in, along; twice this across) and {@link #TOL_DEG} */
    public static final double TOL_IN = 0.5, TOL_DEG = 1.5;
    /** a creep / wiggle move ends after this even if not arrived (the stop face on the FLOWER stops the robot) */
    public static final double MOVE_TIMEOUT_S = 1.2;
    /** a move counts as blocked (= done) after this long without {@link #PROGRESS_IN} of progress (s) */
    public static final double BLOCKED_S = 0.3, PROGRESS_IN = 0.1;
    /** the back-off ends after this even if not arrived */
    public static final double BACK_OFF_TIMEOUT_S = 1.5;
    /** the robot must be still within this after the start (else refused) */
    public static final double STILL_WAIT_S = 1.0;
    /** pose missing this long while driving = drive 0 and stow in place */
    public static final double POSE_LOST_S = 0.25;
    /** still = slower than these (ScoopControl's "robot slow") */
    public static final double STILL_IN_S = 2.0, STILL_DEG_S = 10.0;
    /** stow: the swing + a margin before DONE */
    public static final double STOW_WAIT_S = LR1Config.SCOOP_MOVE_S + 0.05;

    /** worst case from start to DONE (s): still wait, deploy, the collect cap, the back-off, the stow */
    public static double maxSeconds() {
        return STILL_WAIT_S + LR1Config.SCOOP_MOVE_S + COLLECT_MAX_S + BACK_OFF_TIMEOUT_S + STOW_WAIT_S;
    }

    /** the AUTO collect targets in order: {forward in from the anchor, yaw deg}; the last = the back-off */
    public static double[][] targets() {
        double in = FlowerPlan.APPROACH_TO_CONTACT_IN;
        double[][] t = new double[2 + 2 * WIGGLE_CYCLES + 1][];
        int k = 0;
        t[k++] = new double[]{in, 0};
        for (int c = 0; c < WIGGLE_CYCLES; c++) {
            t[k++] = new double[]{in - WIGGLE_BACK_IN, yawOf(c)};
            t[k++] = new double[]{in, yawOf(c)};
        }
        t[k++] = new double[]{in, 0};                        // DWELL
        t[k] = new double[]{0, 0};                           // BACK_OFF
        return t;
    }

    static double yawOf(int cycle) {
        int m = cycle % 3;
        return m == 0 ? 0 : m == 1 ? WIGGLE_YAW_DEG : -WIGGLE_YAW_DEG;
    }

    /** one loop's inputs (the caller fills every field) */
    public static final class Inputs {
        /** pose in ANY fixed frame (AUTO: field; TeleOp: the Pinpoint's own), null = not healthy this loop */
        public AutoField.Pose pose;
        /** the robot is still (see {@link Motion}) */
        public boolean still;
        public boolean rollerJam, indexerJam;
        /** indexer encoder speed (ticks/s; NaN = unknown) for the packed-stack rule */
        public double idxVel = Double.NaN;
        /** balls held (-1 = unknown: the time cap decides) */
        public int balls = -1;
        /** absolute time the collect must start its back-off by (AUTO budget; +inf = none) */
        public double deadline = Double.POSITIVE_INFINITY;
    }

    public static final class Out {
        /** wheel powers {FL, FR, BL, BR}; null = not the sequence's (TeleOp: the driver drives; AUTO: 0) */
        public double[] drive;
        public double rollers, indexer;
        public ScoopControl.Cmd scoop = ScoopControl.Cmd.NONE;
        /** never anything else from this class (tests assert them every loop) */
        public final double kicker = 0, shooterRpm = 0;
        public final boolean gateLocked = true;
    }

    private final TeleOpConfig cfg;
    private State state = State.IDLE;
    private boolean wiggle = true;
    private AutoField.Pose anchor;
    private double stateT, collectT, deployT = Double.NaN, poseLostSince = Double.NaN;
    private int target = 0;
    private boolean feedOff = false;
    private String fault = null, endReason = "";
    private final Out out = new Out();
    // packed-stack rule (as ManualLogic's RB store)
    private boolean packed = false;
    private double packedT = -1e9, idxRunSince = Double.NaN, idxStallSince = Double.NaN;

    public FlowerCollect(TeleOpConfig cfg) {
        this.cfg = cfg;
    }

    /** AUTO collect at the deploy station the robot is at now; null = started, else why not */
    public String startAuto(double t) {
        return start(t, true);
    }

    /** TeleOp manual collect: scoop down + collector + indexer, the driver drives; null = started */
    public String startManual(double t) {
        return start(t, false);
    }

    private String start(double t, boolean auto) {
        if (active()) {
            return "already collecting";
        }
        wiggle = auto;
        anchor = null;
        fault = null;
        endReason = "";
        feedOff = false;
        target = 0;
        packed = false;
        deployT = Double.NaN;
        poseLostSince = Double.NaN;
        go(State.SETTLE, t);
        return null;
    }

    /** B / stick takeover / AUTO fault: drive 0, collector + indexer off, scoop UP in place */
    public void cancel(double t, String why) {
        if (!active() || state == State.STOW) {
            return;
        }
        endReason = why;
        feedOff = true;
        if (state == State.SETTLE) {
            go(State.DONE, t);                               // the scoop never went down
        } else {
            go(State.STOW, t);
        }
    }

    public Out update(double t, Inputs in) {
        Out o = out;
        o.scoop = ScoopControl.Cmd.NONE;
        o.drive = null;
        if (!Double.isNaN(deployT) && t - deployT >= LR1Config.SCOOP_PWM_OFF_S && state != State.STOW) {
            deployT = Double.NaN;
            o.scoop = ScoopControl.Cmd.PWM_OFF;               // resting on the bottom stop
        }
        if (in.pose == null) {
            if (Double.isNaN(poseLostSince)) {
                poseLostSince = t;
            }
        } else {
            poseLostSince = Double.NaN;
        }
        boolean collecting = state == State.IN || state == State.WIGGLE_BACK || state == State.WIGGLE_IN
                || state == State.DWELL || state == State.HOLD || state == State.BACK_OFF;
        if (collecting && !feedOff && (in.rollerJam || in.indexerJam)) {
            feedOff = true;
            fault = (in.rollerJam ? "COLLECTOR" : "INDEXER") + " JAM (stall guard)";
            if (state != State.BACK_OFF) {
                endReason = fault;
                go(wiggle ? State.BACK_OFF : State.STOW, t);
            }
        }
        if (wiggle && collecting && state != State.HOLD && !Double.isNaN(poseLostSince)
                && t - poseLostSince >= POSE_LOST_S) {
            fault = "pose lost";
            endReason = fault;
            feedOff = true;
            go(State.STOW, t);
        }
        if (collecting && state != State.BACK_OFF && state != State.STOW) {
            String end = endCheck(t, in);
            if (end != null) {
                endReason = end;
                go(wiggle ? State.BACK_OFF : State.STOW, t);
            }
        }

        switch (state) {
            case IDLE:
            case DONE:
                break;
            case SETTLE:
                o.drive = zero();
                if (in.still && (!wiggle || in.pose != null)) {
                    anchor = in.pose;
                    o.scoop = ScoopControl.Cmd.DEPLOY;
                    deployT = t;
                    go(State.DEPLOY, t);
                } else if (t - stateT >= STILL_WAIT_S) {
                    fault = wiggle && in.pose == null ? "no pose" : "robot not still";
                    endReason = "refused: " + fault;
                    go(State.DONE, t);
                }
                break;
            case DEPLOY:
                o.drive = zero();
                if (t - stateT >= LR1Config.SCOOP_MOVE_S) {
                    collectT = t;
                    target = 0;
                    go(wiggle ? State.IN : State.HOLD, t);
                }
                break;
            case IN:
            case WIGGLE_BACK:
            case WIGGLE_IN:
                if (move(o, t, in, targets()[target], MOVE_TIMEOUT_S)) {
                    target++;
                    go(target == targets().length - 2 ? State.DWELL
                            : target % 2 == 1 ? State.WIGGLE_BACK : State.WIGGLE_IN, t);
                }
                break;
            case DWELL:
                move(o, t, in, targets()[targets().length - 2], Double.POSITIVE_INFINITY);
                if (t - stateT >= DWELL_S) {
                    endReason = "wiggle done";
                    go(State.BACK_OFF, t);
                }
                break;
            case HOLD:
                break;                                       // the driver drives
            case BACK_OFF:
                if (move(o, t, in, targets()[targets().length - 1], BACK_OFF_TIMEOUT_S)) {
                    feedOff = true;
                    go(State.STOW, t);
                }
                break;
            case STOW:
                o.drive = zero();
                if (stowNotSent) {
                    o.scoop = ScoopControl.Cmd.STOW;
                    stowNotSent = false;
                    deployT = Double.NaN;
                }
                if (t - stateT >= STOW_WAIT_S) {
                    go(State.DONE, t);
                }
                break;
            default:
                break;
        }
        boolean feed = !feedOff && (state == State.IN || state == State.WIGGLE_BACK || state == State.WIGGLE_IN
                || state == State.DWELL || state == State.HOLD || state == State.BACK_OFF);
        o.rollers = feed ? COLLECTOR_POWER : 0;
        o.indexer = packRule(t, feed ? STORE_POWER : 0, in.idxVel, feed);
        return o;
    }

    private boolean stowNotSent = false;

    /** null = keep collecting; else why it ends now */
    private String endCheck(double t, Inputs in) {
        if (in.balls >= BALLS_FULL) {
            return in.balls + " balls";
        }
        double cap = wiggle ? COLLECT_MAX_S : MANUAL_MAX_S;
        if (t - collectT >= cap) {
            return String.format(Locale.US, "time cap %.0f s", cap);
        }
        if (t >= in.deadline) {
            return "AUTO deadline";
        }
        return null;
    }

    /** drives toward an anchor-relative target; true = arrived or timed out (drive 0 this loop then) */
    private boolean move(Out o, double t, Inputs in, double[] tgt, double timeoutS) {
        if (in.pose == null || anchor == null) {
            o.drive = zero();
            return false;
        }
        AutoField.Pose goal = FlowerPlan.offset(anchor, tgt[0], tgt[1]);
        double[] p = CreepDrive.powers(in.pose, goal);
        // blocked (e.g. the stop face on the FLOWER): no progress for BLOCKED_S = done - the hub's speed control would
        // otherwise push harder and harder
        double err = in.pose.distanceTo(goal)
                + Math.abs(AutoField.normalizeDeg(goal.headingDeg - in.pose.headingDeg)) / 10.0;
        if (Double.isNaN(bestErr) || err < bestErr - PROGRESS_IN) {
            bestErr = err;
            bestT = t;
        }
        if (p == null || t - stateT >= timeoutS || t - bestT >= BLOCKED_S) {
            o.drive = zero();
            return true;
        }
        o.drive = p;
        return false;
    }

    private double bestErr = Double.NaN, bestT = 0;

    private void go(State s, double t) {
        bestErr = Double.NaN;
        if (s == State.STOW && state != State.STOW) {
            stowNotSent = true;
        }
        state = s;
        stateT = t;
    }

    /**
     * ManualLogic's RB-store packed-stack rule: stalled (|vel| < packStallTicksPerS) for packStallS after packMinRunS
     * of running = PACKED: indexer 0, rest packRestS, push again - before MotorGuard's 0.3 s stall rule can latch a JAM.
     */
    private double packRule(double t, double idx, double vel, boolean storing) {
        if (!storing) {
            idxRunSince = Double.NaN;
            idxStallSince = Double.NaN;
            packed = false;
            return idx;
        }
        if (packed && t - packedT < cfg.packRestS) {
            idxRunSince = Double.NaN;
            idxStallSince = Double.NaN;
            return 0;
        }
        if (Double.isNaN(idxRunSince)) {
            idxRunSince = t;
        }
        boolean stalled = Double.isFinite(vel) && Math.abs(vel) < cfg.packStallTicksPerS;
        if (!stalled) {
            idxStallSince = Double.NaN;
            if (t - idxRunSince >= cfg.packMinRunS) {
                packed = false;
            }
        } else if (Double.isNaN(idxStallSince)) {
            idxStallSince = t;
        }
        if (t - idxRunSince >= cfg.packMinRunS && stalled && t - idxStallSince >= cfg.packStallS) {
            packed = true;
            packedT = t;
            idxRunSince = Double.NaN;
            idxStallSince = Double.NaN;
            return 0;
        }
        return idx;
    }

    private static double[] zero() {
        return new double[4];
    }

    public State state() {
        return state;
    }

    /** started and not DONE */
    public boolean active() {
        return state != State.IDLE && state != State.DONE;
    }

    /** the sequence commands the drive now (AUTO collect; never in the TeleOp's manual HOLD) */
    public boolean drives() {
        return active() && state != State.HOLD;
    }

    /** the stack is packed on the gate (indexer resting) */
    public boolean packed() {
        return packed;
    }

    /** last fault (JAM, pose lost, refused), null = none */
    public String fault() {
        return fault;
    }

    /** why the collect ended / is ending ("" while running) */
    public String endReason() {
        return endReason;
    }

    /** where the AUTO collect started (null before / manual) */
    public AutoField.Pose anchor() {
        return anchor;
    }

    public String status() {
        return state + (endReason.isEmpty() ? "" : " (" + endReason + ")") + (packed ? " packed" : "");
    }

    /**
     * Creep P-controller (pure): from the pose now to a goal pose (same frame), robot-centric forward / left / turn
     * powers capped at {@link #CREEP_POWER} / {@link #TURN_POWER_MAX}, mixed for the mecanum drive.
     */
    public static final class CreepDrive {
        private CreepDrive() {
        }

        /** @return wheel powers {FL, FR, BL, BR}, or null = arrived */
        public static double[] powers(AutoField.Pose now, AutoField.Pose goal) {
            double h = Math.toRadians(now.headingDeg), c = Math.cos(h), s = Math.sin(h);
            double dx = goal.x - now.x, dy = goal.y - now.y;
            double eF = dx * c + dy * s, eL = -dx * s + dy * c;
            double eH = AutoField.normalizeDeg(goal.headingDeg - now.headingDeg);
            if (Math.abs(eF) <= TOL_IN && Math.abs(eL) <= 2 * TOL_IN && Math.abs(eH) <= TOL_DEG) {
                return null;
            }
            double f = axis(eF, KP_IN, TOL_IN, CREEP_POWER);
            double l = axis(eL, KP_IN, 2 * TOL_IN, CREEP_POWER);
            double w = axis(eH, KP_DEG, TOL_DEG, TURN_POWER_MAX);
            double[] p = MecanumMix.mix(f, l, w);
            double m = 0;
            for (double v : p) {
                m = Math.max(m, Math.abs(v));
            }
            if (m > MAX_WHEEL_POWER) {
                for (int i = 0; i < 4; i++) {
                    p[i] *= MAX_WHEEL_POWER / m;
                }
            }
            return p;
        }

        static double axis(double err, double kp, double tol, double cap) {
            if (Math.abs(err) <= tol) {
                return 0;
            }
            double p = Math.min(cap, Math.max(MIN_POWER, Math.abs(kp * err)));
            return Math.signum(err) * p;
        }
    }

    /** speed from consecutive poses -> "still" (pure) */
    public static final class Motion {
        private AutoField.Pose last;
        private double lastT = Double.NaN, inS = Double.NaN, degS = Double.NaN;

        public void update(double t, AutoField.Pose p) {
            if (p == null) {
                last = null;
                inS = Double.NaN;
                degS = Double.NaN;
                return;
            }
            if (last != null && t - lastT > 1e-4) {
                inS = last.distanceTo(p) / (t - lastT);
                degS = Math.abs(AutoField.normalizeDeg(p.headingDeg - last.headingDeg)) / (t - lastT);
            }
            last = p;
            lastT = t;
        }

        public boolean still() {
            return inS < STILL_IN_S && degS < STILL_DEG_S;
        }

        public double inS() {
            return inS;
        }
    }
}
