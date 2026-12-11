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
 *       (packed-stack rule: never a stall trip), creep toward the planned contact + {@link #CONTACT_OVERREACH_IN}: the
 *       move ends only on CONTACT (no progress for {@link #BLOCKED_S}: the stop face on the FLOWER), or past the
 *       planned contact (no stop face found: counted, shown), or its timeout - never short by a waypoint tolerance;</li>
 *   <li>WIGGLE: {@link #WIGGLE_CYCLES} x (back {@link #WIGGLE_BACK_IN}, in again to contact), yaw 0 / +{@link
 *       #WIGGLE_YAW_DEG} / -{@link #WIGGLE_YAW_DEG} per cycle, then DWELL {@link #DWELL_S} (drive 0) on the FLOWER;</li>
 *   <li>BACK_OFF to the deploy station (collector + indexer still ON: a half-taken POLLEN keeps coming in);</li>
 *   <li>STOW: collector + indexer OFF, scoop UP, wait the swing -> DONE.</li>
 * </ol>
 * IN / WIGGLE / DWELL end early (-> BACK_OFF) at {@link #BALLS_FULL} balls counted (when a count is known), at
 * {@link #COLLECT_MAX_S} after IN began, or at the caller's deadline (AUTO: the 30 s budget). A stall-guard JAM of the
 * collector or the indexer = rollers + indexer 0 at once, BACK_OFF, STOW (fault shown).
 *
 * <p>Review 1 (Opus): the scoop is NEVER swung up near the FLOWER (it would rake up through the ring / stall against
 * it). A stop near the FLOWER ({@link #cancel}: B, X, stick takeover, an AUTO fault; a pose loss; a manual collect's
 * end) puts it in CLEAR_WAIT: drive 0 (AUTO) or the driver's (TeleOp), collector + indexer OFF, scoop PWM OFF = limp
 * on its bottom stop. It stows by itself once CLEAR - {@link #STOW_CLEAR_IN} back from the contact line (AUTO
 * anchor), or backed that far since the stop - and still. In the AUTO collect (not an external stop) a returning pose
 * gives one more controlled BACK_OFF. No pose = it stays limp. {@link #forceStow} (TeleOp: B / X again) stows now.
 *
 * <p>MANUAL collect ({@link #startManual}, TeleOp): SETTLE, DEPLOY, then HOLD = collector + indexer ON while the DRIVER
 * drives ({@link Out#drive} null) until cancel / {@link #BALLS_FULL} / {@link #MANUAL_MAX_S} / a JAM -> CLEAR_WAIT.
 *
 * <p>Every loop, in every state: kicker 0, flywheel 0, gate LOCKED ({@link Out}: constants, asserted by the tests).
 * The robot is held still (drive 0) whenever the scoop swings.
 */
public final class FlowerCollect {
    public enum State { IDLE, EARLY, SETTLE, DEPLOY, IN, WIGGLE_BACK, WIGGLE_IN, DWELL, HOLD, BACK_OFF, CLEAR_WAIT, STOW_SETTLE, STOW, DONE }

    // ---------------- tuning: every value TODO(robot tune) on a practice FLOWER ----------------

    /** collector (rollers) IN: MANUAL's RT collect power (proven on the robot) */
    public static final double COLLECTOR_POWER = ManualLogic.COLLECT_POWER;
    /** indexer IN while collecting = MANUAL's RB STORE power (0.4, into the LOCKED gate) - never the 0.9 shot feed */
    public static final double STORE_POWER = ManualLogic.PACK_POWER;
    /** TODO(robot tune): back-and-forth stroke (in) */
    public static final double WIGGLE_BACK_IN = 2.0;
    /** TODO(robot tune): number of back-and-forth cycles */
    public static final int WIGGLE_CYCLES = 1;           // 11 Dec coach: 3 not needed (robot run: all collected)
    /** TODO(robot tune): yaw of the 2nd / 3rd cycle (+ / -, deg) to reach the POLLEN at the FLOWER's sides */
    public static final double WIGGLE_YAW_DEG = 4.0;
    /** TODO(robot tune): pause on the FLOWER after the wiggle (s) */
    public static final double DWELL_S = 0.3;            // 11 Dec coach: 0.6 -> 0.3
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
    // 11 Dec coach: 0.15 worked, faster wanted. 0.20 pushes ~28 N at most on contact (4 x 435 RPM, 52 mm wheels,
    // stall x 0.2), well under the v18 scoop stop's 93 / 118 N; contact still ends on 0.3 s of no progress.
    public static final double CREEP_POWER = 0.20;
    public static final double TURN_POWER_MAX = 0.15;
    /** no wheel ever above this while the sequence drives (creep + a correction) */
    public static final double MAX_WHEEL_POWER = 0.25;
    /** TODO(robot tune): P gains (power per in / per deg) and the least power that still moves the robot */
    public static final double KP_IN = 0.05, KP_DEG = 0.01, MIN_POWER = 0.04;
    /** waypoint arrived (wiggle back, back-off): within this (in, along; twice this across) and {@link #TOL_DEG} */
    public static final double TOL_IN = 0.5, TOL_DEG = 1.5;
    /**
     * Contact moves aim this far PAST the planned contact (TODO(robot tune)) so they end on the stop face (no
     * progress = contact) and never short of it; reaching the over-reach point within {@link #CONTACT_TOL_IN} = no
     * stop face found (the body is still >= 0.5 in off the FLOWER there: FlowerCollectTest)
     */
    public static final double CONTACT_OVERREACH_IN = 0.5, CONTACT_TOL_IN = 0.15;
    /** a creep / wiggle move ends after this even if not arrived */
    public static final double MOVE_TIMEOUT_S = 1.5;
    /** a move counts as blocked (= done; on a contact move = CONTACT) after this long without {@link #PROGRESS_IN} */
    public static final double BLOCKED_S = 0.3, PROGRESS_IN = 0.1;
    /**
     * 11 Dec robot log (flower_131435): the strokes crawled at 1-3 in/s (P 0.05 / in gave 0.04-0.12 power near the
     * targets, backing out of the FLOWER drags) and only "arrived" once the heading drift was back inside 1.5 deg; in
     * the 3-wiggle run the back strokes ended as "blocked" after 0.1 in. The IN / WIGGLE strokes now drive at
     * least STROKE_MIN_POWER with STROKE_KP_IN (capped by CREEP_POWER), arrive on the along error with STROKE_TOL_DEG,
     * and a contact is confirmed after CONTACT_BLOCKED_S of no progress once the stroke has made progress (before:
     * the 0.3 s rule). TODO(robot tune)
     */
    public static final double STROKE_KP_IN = 0.15, STROKE_MIN_POWER = 0.10, STROKE_TOL_DEG = 3.0;
    public static final double CONTACT_BLOCKED_S = 0.2, STROKE_TOL_IN = 0.25;
    /**
     * review 1 (early deploy): forward travel along the stroke that arms the short contact timer, and a stall more than
     * STALL_SHORT_IN short of the planned contact = a failed stroke (back off, logged), never a contact. TODO(robot tune)
     */
    public static final double STROKE_ARM_IN = 0.3, STALL_SHORT_IN = 1.5;
    /** the back-off ends after this even if not arrived */
    public static final double BACK_OFF_TIMEOUT_S = 1.5;
    /** the robot must be still within this after the start (else refused) */
    public static final double STILL_WAIT_S = 1.0;
    /** pose missing this long while driving = drive 0, scoop limp (CLEAR_WAIT) */
    public static final double POSE_LOST_S = 0.25;
    /** still = slower than these (ScoopControl's "robot slow") */
    public static final double STILL_IN_S = 2.0, STILL_DEG_S = 10.0;
    /** stow: the swing + a margin before DONE */
    public static final double STOW_WAIT_S = LR1Config.SCOOP_MOVE_S + 0.05;
    /** TODO(robot tune): the scoop may swing UP only this far back from the FLOWER contact (in) */
    public static final double STOW_CLEAR_IN = 3.0;

    /**
     * worst case from start to DONE (s): still wait, deploy, the collect cap, the back-off + its one retry, the
     * stow-settle wait, the stow (a pose outage is not budgeted: the retry is refused past {@link Inputs#recoverBy})
     */
    public static double maxSeconds() {
        return STILL_WAIT_S + LR1Config.SCOOP_MOVE_S + COLLECT_MAX_S + 2 * BACK_OFF_TIMEOUT_S + STILL_WAIT_S
                + STOW_WAIT_S;
    }

    /** the AUTO collect targets in order: {forward in from the anchor, yaw deg}; the last = the back-off */
    public static double[][] targets() {
        double in = FlowerPlan.APPROACH_TO_CONTACT_IN + CONTACT_OVERREACH_IN;
        double[][] t = new double[1 + 2 * WIGGLE_CYCLES + 1][];
        int k = 0;
        t[k++] = new double[]{in, 0};
        for (int c = 0; c < WIGGLE_CYCLES; c++) {
            t[k++] = new double[]{FlowerPlan.APPROACH_TO_CONTACT_IN - WIGGLE_BACK_IN, yawOf(c)};
            t[k++] = new double[]{in, yawOf(c)};
        }
        t[k] = new double[]{0, 0};                           // BACK_OFF
        return t;
    }

    /** targets()[i] is a contact move (IN / WIGGLE_IN) */
    static boolean contactTarget(int i) {
        return i < targets().length - 1 && i % 2 == 0;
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
        /**
         * review 3: the last time a recovery (the one retried back-off after a pose loss) may START (AUTO: it must still
         * fit the back-off, the stow and the park; +inf = none). Later = the scoop stays limp, the robot stays put
         */
        public double recoverBy = Double.POSITIVE_INFINITY;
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
    private AutoField.Pose anchor, lastPose, stopPose;
    private double stateT, collectT, deployT = Double.NaN, poseLostSince = Double.NaN;
    private int target = 0, contacts = 0, noContacts = 0, backOffRetries = 0;
    private boolean feedOff = false, external = false, limpNotSent = false, forced = false;
    /** review 3: the last ACCEPTED pose and when; a rejected (jumped) pose latches poseFault */
    private AutoField.Pose lastGood;
    private double lastGoodT = Double.NaN;
    private String poseFault = null;
    /** review 3: a returned pose must be within this of the last good one (robot commanded still meanwhile) */
    public static final double JUMP_IN = 2.0, JUMP_IN_S = 30.0, JUMP_DEG = 15.0, JUMP_DEG_S = 90.0;
    /**
     * review 4: while THIS sequence had the wheels (commanded 0 or the creep, never the driver) since the last good
     * pose, the envelope never grows past this, whatever the gap: coast + a nudge by another robot. TODO(robot tune)
     */
    public static final double JUMP_MAX_IN = 4.0, JUMP_MAX_DEG = 20.0;
    /** every loop since the last good pose had the wheels under this sequence (o.drive != null) */
    private boolean wheelsOursSinceGood = true;
    /** review 4: the largest accepted pose correction after a dropout (in) - widens the back-off and "clear" */
    private double poseErr = 0;
    /** review 5: a pose came back after a dropout (> POSE_GAP_S) during this collect */
    private boolean poseUncertain = false;
    /** 11 Dec: deployed during the approach leg (EARLY) */
    private boolean early = false, deployNotSent = false;
    /** review 1: when the early swing started (deployT is only the PWM-off timer and is cleared by it) */
    private double swingT = Double.NaN;
    /** a pose gap longer than this is a dropout (not a loop) */
    public static final double POSE_GAP_S = 0.1;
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
        poseFault = null;
        forced = false;
        poseErr = 0;
        poseUncertain = false;
        stopPose = null;
        fault = null;
        endReason = "";
        feedOff = false;
        external = false;
        target = 0;
        contacts = 0;
        noContacts = 0;
        backOffRetries = 0;
        packed = false;
        deployT = Double.NaN;
        poseLostSince = Double.NaN;
        lastInAlong = Double.NaN;
        early = false;
        swingT = Double.NaN;
        tailUntil = Double.NEGATIVE_INFINITY;
        stalledShort = 0;
        go(State.SETTLE, t);
        return null;
    }

    /**
     * 11 Dec (coach): EARLY DEPLOY - the scoop goes DOWN while Pedro still drives the last approach leg (the AUTO
     * sequencer checked the window: FlowerPlan.earlyRefusal). The drive stays Pedro's (Out.drive null), the collector
     * + indexer stay OFF during the swing (as every scoop swing), the PWM goes off SCOOP_PWM_OFF_S after this command.
     * {@link #arrived} then skips SETTLE / DEPLOY. A cancel before / at the arrival = limp, never a stow.
     */
    public String startEarly(double t) {
        String r = start(t, true);
        if (r != null) {
            return r;
        }
        early = true;
        deployT = t;
        swingT = t;                                          // review 1: the swing start (deployT is the PWM timer)
        deployNotSent = true;
        go(State.EARLY, t);
        return null;
    }

    /** Pedro arrived at the station after an early deploy: IN at once if the swing is over, else wait its rest */
    public void arrived(double t, AutoField.Pose pose) {
        if (state != State.EARLY) {
            return;
        }
        anchor = pose != null ? pose : lastPose;
        if (anchor == null) {
            limp(t);
            return;
        }
        if (t - swingT >= LR1Config.SCOOP_MOVE_S) {
            collectT = t;
            target = 0;
            go(State.IN, t);
        } else {
            go(State.DEPLOY, swingT);                        // the swing's remaining time, drive 0
        }
    }

    /** the scoop was deployed early (during the approach leg) */
    public boolean early() {
        return early;
    }

    /**
     * B / X / stick takeover / AUTO fault: drive 0 (the TeleOp driver gets it back), collector + indexer off. Clear of
     * the FLOWER (or still on the station swinging down): scoop UP; near it: CLEAR_WAIT with the scoop limp.
     */
    public void cancel(double t, String why) {
        cancel(t, why, false);
    }

    /**
     * @param keepFeed 11 Dec: a NORMAL stop (TeleOp X): the collector + indexer keep running (limp-wait, lift, tail);
     *                 false (B, a stick takeover, an AUTO fault): off at once
     */
    public void cancel(double t, String why, boolean keepFeed) {
        if (!active() || state == State.STOW || state == State.CLEAR_WAIT || state == State.STOW_SETTLE) {
            if (state == State.CLEAR_WAIT || state == State.STOW_SETTLE) {
                external = true;                             // e.g. an AUTO fault after a pose loss: no more back-off
            }
            feedOff |= !keepFeed;                            // a fault / B also ends a running tail at once
            return;
        }
        endReason = why;
        feedOff |= !keepFeed;
        external = true;
        if (state == State.SETTLE) {
            go(State.DONE, t);                               // the scoop never went down
        } else if (state == State.EARLY || (early && state == State.DEPLOY)) {
            limp(t);                                         // early deploy: maybe moving / not on the station
        } else if (state == State.DEPLOY) {
            go(State.STOW, t);                               // held still on the station: swing back up
        } else if (clear(lastPose)) {
            go(State.STOW_SETTLE, t);
        } else {
            limp(t, keepFeed);
        }
    }

    /** TeleOp B / X again while CLEAR_WAIT: the driver says it is clear - stow now */
    public void forceStow(double t) {
        forceStow(t, true);
    }

    /** @param keepFeed review 2: false (B) = the collector + indexer stop BEFORE the lift request */
    public void forceStow(double t, boolean keepFeed) {
        if (state == State.CLEAR_WAIT) {
            feedOff |= !keepFeed;
            endReason = endReason + "; lifted by the driver";
            forced = true;                                   // review 3: still through STOW_SETTLE (wheels 0, still)
            go(State.STOW_SETTLE, t);
        }
    }

    private void limp(double t) {
        limp(t, false);
    }

    /** @param keepFeed a NORMAL stop (TeleOp X, the manual cap / 4 balls): the collector + indexer keep running */
    private void limp(double t, boolean keepFeed) {
        feedOff |= !keepFeed;
        stopPose = stopPose == null ? lastPose : stopPose;   // "backed away" counts from the FIRST stop
        limpNotSent = true;
        go(State.CLEAR_WAIT, t);
    }

    /** the scoop may swing up here: CLEAR of the contact line (AUTO anchor) or backed far enough since the stop */
    private boolean clear(AutoField.Pose p) {
        if (p == null) {
            return false;
        }
        if (wiggle && anchor != null && along(anchor, p) <= FlowerPlan.APPROACH_TO_CONTACT_IN - STOW_CLEAR_IN - poseErr) {
            return true;
        }
        return stopPose != null && -along(stopPose, p) >= STOW_CLEAR_IN + poseErr;
    }

    /** how far {@code p} is ahead of {@code ref} along ref's heading (in) */
    static double along(AutoField.Pose ref, AutoField.Pose p) {
        double h = Math.toRadians(ref.headingDeg);
        return (p.x - ref.x) * Math.cos(h) + (p.y - ref.y) * Math.sin(h);
    }

    public Out update(double t, Inputs in) {
        Out o = out;
        o.scoop = ScoopControl.Cmd.NONE;
        o.drive = null;
        // review 3: a pose is accepted only within speed x gap + margin of the last good one (a rebooted Pinpoint
        // returns (0, 0, 0)); a jump latches poseFault: never drive / stow on a pose again (limp; the driver may lift)
        if (poseFault != null) {
            in.pose = null;
        } else if (active() && in.pose != null && lastGood != null) {   // idle: the driver may drive fast
            double gap = t - lastGoodT, d = in.pose.distanceTo(lastGood);
            double dh = Math.abs(AutoField.normalizeDeg(in.pose.headingDeg - lastGood.headingDeg));
            double maxIn = JUMP_IN + JUMP_IN_S * gap, maxDeg = JUMP_DEG + JUMP_DEG_S * gap;
            if (wheelsOursSinceGood) {
                maxIn = Math.min(maxIn, JUMP_MAX_IN);        // review 4: the gap never widens it (wheels held)
                maxDeg = Math.min(maxDeg, JUMP_MAX_DEG);
            }
            if (d > maxIn || dh > maxDeg) {
                poseFault = String.format(Locale.US, "POSE JUMP %.0f in / %.0f deg after %.2f s (Pinpoint reset?)",
                        d, dh, gap);
                fault = poseFault;
                endReason = poseFault;
                in.pose = null;
                external = true;                             // never drives again (AUTO: FAULT; TeleOp: the driver)
                feedOff = true;
                if (state == State.SETTLE) {
                    go(State.DONE, t);
                } else if (active() && state != State.STOW && state != State.CLEAR_WAIT) {
                    limp(t);
                }
            } else if (gap > POSE_GAP_S) {
                // review 4: an accepted return after a dropout may still be this far off: the back-off goes that much
                // further and "clear" needs that much more room
                poseErr = Math.max(poseErr, d);
                poseUncertain = true;
                // review 5: never resume the inward collection on a corrected pose - straight to the controlled
                // back-off (the AUTO then does not park)
                if (state == State.IN || state == State.WIGGLE_BACK || state == State.WIGGLE_IN
                        || state == State.DWELL) {
                    endReason = "pose uncertain after dropout";
                    go(State.BACK_OFF, t);
                }
            }
        }
        if (in.pose != null) {
            lastPose = in.pose;
            lastGood = in.pose;
            lastGoodT = t;
            wheelsOursSinceGood = true;
        }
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
                if (wiggle) {
                    go(State.BACK_OFF, t);
                } else {
                    limp(t);
                }
            }
        }
        collecting = state == State.IN || state == State.WIGGLE_BACK || state == State.WIGGLE_IN
                || state == State.DWELL || state == State.BACK_OFF;
        if (wiggle && collecting && !Double.isNaN(poseLostSince) && t - poseLostSince >= POSE_LOST_S) {
            fault = "pose lost";
            endReason = fault;
            limp(t);                                         // no pose = no "still" / "clear": never stow blind
        }
        if (state == State.IN || state == State.WIGGLE_BACK || state == State.WIGGLE_IN || state == State.DWELL
                || state == State.HOLD) {
            String end = endCheck(t, in);
            if (end != null) {
                endReason = end;
                if (wiggle) {
                    go(State.BACK_OFF, t);
                } else {
                    limp(t, true);                           // manual cap / 4 balls: a normal end, feed on
                }
            }
        }

        switch (state) {
            case IDLE:
            case DONE:
                break;
            case EARLY:
                if (deployNotSent) {
                    o.scoop = ScoopControl.Cmd.DEPLOY;        // Pedro keeps driving (o.drive null)
                    deployNotSent = false;
                }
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
                if (move(o, t, in, target, MOVE_TIMEOUT_S)) {
                    if (stalledShort > 0) {
                        // review 1: not a contact - end the collect through the normal back-off (logged)
                        endReason = String.format(Locale.US, "stroke stalled %.1f in short of the contact", stalledShort);
                        stalledShort = 0;
                        go(State.BACK_OFF, t);
                        break;
                    }
                    target++;
                    go(target == targets().length - 1 ? State.DWELL
                            : target % 2 == 1 ? State.WIGGLE_BACK : State.WIGGLE_IN, t);
                }
                break;
            case DWELL:
                o.drive = zero();                            // resting on the stop face, no push
                if (t - stateT >= DWELL_S) {
                    endReason = String.format(Locale.US, "wiggle done, stop face %d/%d", contacts,
                            contacts + noContacts);
                    go(State.BACK_OFF, t);
                }
                break;
            case HOLD:
                break;                                       // the driver drives
            case BACK_OFF:
                if (move(o, t, in, targets().length - 1, BACK_OFF_TIMEOUT_S)) {
                    // 11 Dec coach: the collector + indexer keep running through the settle, the lift and the tail
                    if (clear(in.pose)) {
                        go(State.STOW_SETTLE, t);
                    } else {
                        limp(t);
                    }
                }
                break;
            case CLEAR_WAIT:
                if (limpNotSent) {
                    o.scoop = ScoopControl.Cmd.PWM_OFF;       // limp on its bottom stop
                    limpNotSent = false;
                    deployT = Double.NaN;
                }
                // AUTO collect: drive 0; a TeleOp takeover / manual: the driver drives
                o.drive = wiggle && !external ? zero() : null;
                if (clear(in.pose) && in.still) {
                    go(State.STOW_SETTLE, t);
                    o.drive = zero();
                } else if (wiggle && !external && in.pose != null && backOffRetries < 1) {
                    if (t <= in.recoverBy) {
                        backOffRetries++;                    // the pose is back: one more controlled back-off
                        go(State.BACK_OFF, t);
                    } else {
                        backOffRetries++;                    // review 3: no time left to back off + stow + park
                        fault = "no time to recover before the park - scoop left limp, robot stays";
                        endReason = fault;
                        external = true;
                    }
                }
                break;
            case STOW_SETTLE:
                // review 2: lift only with the wheels commanded 0 (from the previous loop on), measured still and clear
                o.drive = zero();
                if (t > stateT && in.still && (forced || clear(in.pose))) {
                    go(State.STOW, t);
                    o.scoop = ScoopControl.Cmd.STOW;
                    stowNotSent = false;
                    deployT = Double.NaN;
                    tailUntil = t + COLLECT_TAIL_S;
                } else if ((!forced && (in.pose == null || !clear(in.pose))) || t - stateT >= STILL_WAIT_S) {
                    forced = false;
                    limp(t);
                }
                break;
            case STOW:
                o.drive = zero();
                if (stowNotSent) {
                    o.scoop = ScoopControl.Cmd.STOW;
                    stowNotSent = false;
                    deployT = Double.NaN;
                    tailUntil = t + COLLECT_TAIL_S;
                }
                if (t - stateT >= STOW_WAIT_S) {
                    go(State.DONE, t);
                }
                break;
            default:
                break;
        }
        // 11 Dec coach ("going back from the FLOWER the collector stops, that misses balls"): after a NORMAL end the
        // collector + indexer (store, gate locked) also run through CLEAR_WAIT, the settle, the lift and COLLECT_TAIL_S
        // after the STOW command; any fault / jam / B / AUTO fault set feedOff (off at once)
        boolean feed = !feedOff && (state == State.IN || state == State.WIGGLE_BACK || state == State.WIGGLE_IN
                || state == State.DWELL || state == State.HOLD || state == State.BACK_OFF
                || state == State.CLEAR_WAIT || state == State.STOW_SETTLE || state == State.STOW
                || (state == State.DONE && t < tailUntil));
        if (feed && state == State.CLEAR_WAIT && t - stateT >= FEED_CLEAR_WAIT_MAX_S) {
            feedOff = true;                                  // review 2: never runs on and on while it waits
            feed = false;
        }
        if (feed && (in.rollerJam || in.indexerJam)) {
            feedOff = true;                                  // the tail / limp-wait part: off at once
            feed = false;
            fault = (in.rollerJam ? "COLLECTOR" : "INDEXER") + " JAM (stall guard)";
        }
        o.rollers = feed ? COLLECTOR_POWER : 0;
        o.indexer = packRule(t, feed ? STORE_POWER : 0, in.idxVel, feed);
        if (o.drive == null) {
            wheelsOursSinceGood = false;                     // the driver (TeleOp) has the wheels: speed envelope
        }
        return o;
    }

    private boolean stowNotSent = false;
    /** the feed tail after a normal stow runs until this (s) */
    private double tailUntil = Double.NEGATIVE_INFINITY;

    /** TODO(robot tune): the collector + indexer keep running this long after the STOW command (11 Dec coach) */
    public static final double COLLECT_TAIL_S = 1.5;
    /** review 2: in CLEAR_WAIT (scoop limp, waiting to be clear) the feed stops after this, whatever the lift does */
    public static final double FEED_CLEAR_WAIT_MAX_S = 1.5;

    /** the collector + indexer still run after the collect ended (the tail) */
    public boolean tailActive(double t) {
        return state == State.DONE && !feedOff && t < tailUntil;
    }

    /** AUTO fault / the 28 s cut: the tail (and any feed) off at once */
    public void stopTail() {
        feedOff = true;
        tailUntil = Double.NEGATIVE_INFINITY;
    }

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

    /**
     * drives toward targets()[i]; true = done this loop (drive 0 then). A waypoint is done when arrived, blocked or
     * timed out; a CONTACT move only on contact (blocked), past the planned contact, or its timeout.
     */
    private boolean move(Out o, double t, Inputs in, int i, double timeoutS) {
        if (in.pose == null || anchor == null) {
            o.drive = zero();
            return false;
        }
        double[] tgt = targets()[i].clone();
        boolean contact = contactTarget(i), stroke = i < targets().length - 1;
        if (i == targets().length - 1) {
            tgt[0] -= poseErr;                               // review 4: back off past the pose uncertainty
        } else if (!contact && !Double.isNaN(lastInAlong)) {
            // 11 Dec log: the back stroke is WIGGLE_BACK_IN from where the stop face really stopped the robot (not
            // from the planned contact: 1.75 in instead of 2, and 0.1 in when the face was 0.9 in short)
            tgt[0] = Math.min(tgt[0], lastInAlong - WIGGLE_BACK_IN);
        }
        AutoField.Pose goal = FlowerPlan.offset(anchor, tgt[0], tgt[1]);
        double[] p = stroke
                ? CreepDrive.powers(in.pose, goal, contact ? CONTACT_TOL_IN : STROKE_TOL_IN, STROKE_KP_IN, STROKE_MIN_POWER,
                STROKE_TOL_DEG)
                : CreepDrive.powers(in.pose, goal, TOL_IN);
        // blocked (e.g. the stop face on the FLOWER): no progress for BLOCKED_S = done - the hub's speed control would
        // otherwise push harder and harder
        double err = in.pose.distanceTo(goal)
                + Math.abs(AutoField.normalizeDeg(goal.headingDeg - in.pose.headingDeg)) / 10.0;
        if (Double.isNaN(bestErr) || err < bestErr - PROGRESS_IN) {
            bestErr = err;
            bestT = t;
        }
        // review 1: the short contact timer is armed only by real FORWARD travel along the stroke (a heading correction
        // with no travel, or a reversal at the stroke start, never counts)
        double alongNow = along(anchor, in.pose);
        if (Double.isNaN(moveStartAlong)) {
            moveStartAlong = alongNow;
        }
        boolean travelled = contact && alongNow - moveStartAlong >= STROKE_ARM_IN;
        double window = travelled ? CONTACT_BLOCKED_S : BLOCKED_S;
        boolean blocked = t - bestT >= window, timeout = t - stateT >= timeoutS;
        if (p == null || timeout || blocked) {
            if (contact) {
                lastInAlong = alongNow;
                double shortBy = FlowerPlan.APPROACH_TO_CONTACT_IN - alongNow;
                if (blocked && p != null && shortBy > STALL_SHORT_IN) {
                    noContacts++;                            // review 1: a stall well short = a failed stroke
                    stalledShort = shortBy;
                } else if (blocked && p != null) {
                    contacts++;                              // the stop face stopped it
                } else {
                    noContacts++;                            // past the planned contact / timed out: no stop face
                }
            }
            o.drive = zero();
            return true;
        }
        o.drive = p;
        return false;
    }

    private double bestErr = Double.NaN, bestT = 0, lastInAlong = Double.NaN, moveStartAlong = Double.NaN;
    /** > 0 = the last contact stroke stalled this far short of the planned contact (in) */
    private double stalledShort = 0;

    private void go(State s, double t) {
        bestErr = Double.NaN;
        moveStartAlong = Double.NaN;
        if (s == State.STOW && state != State.STOW) {
            stowNotSent = true;
        }
        state = s;
        stateT = t;
    }

    /**
     * ManualLogic's RB-store packed-stack rule: stalled (|vel| < idxStillTicksPerS - 11 Dec: 45, a parked encoder reads
     * -20 / 0 / +20) for packStallS after packMinRunS of running = PACKED: indexer 0, rest packRestS, push again -
     * before MotorGuard's 0.3 s stall rule can latch a JAM, and never pushing on the LOCKED gate for long.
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
        boolean stalled = Double.isFinite(vel) && Math.abs(vel) < cfg.idxStillTicksPerS;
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
        return active() && state != State.HOLD && !(state == State.CLEAR_WAIT && (external || !wiggle));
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
        if (state == State.CLEAR_WAIT) {
            return "SCOOP DOWN (limp) - back away " + (int) STOW_CLEAR_IN + " in and stop: it lifts by itself"
                    + (wiggle && !external ? "" : "; B = lift now") + " (" + endReason + ")";
        }
        return state + (endReason.isEmpty() ? "" : " (" + endReason + ")") + (packed ? " packed" : "");
    }

    /** the scoop is down and limp, waiting to be clear of the FLOWER */
    public boolean clearWait() {
        return state == State.CLEAR_WAIT;
    }

    /** contact moves that ended on the stop face / without finding it */
    /** review 5: an accepted pose came back after a dropout during this collect (the AUTO does not park then) */
    public boolean poseUncertain() {
        return poseUncertain;
    }

    /** review 3: a rejected (jumped) pose latched a hard fault (null = none) */
    public String poseFault() {
        return poseFault;
    }

    public int contacts() {
        return contacts;
    }

    public int noContacts() {
        return noContacts;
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
            return powers(now, goal, TOL_IN);
        }

        /** @param tolIn the along-track arrival tolerance (in) */
        public static double[] powers(AutoField.Pose now, AutoField.Pose goal, double tolIn) {
            return powers(now, goal, tolIn, KP_IN, MIN_POWER, TOL_DEG);
        }

        /** the strokes: along-track gain / least power, and the heading tolerance that still counts as arrived */
        public static double[] powers(AutoField.Pose now, AutoField.Pose goal, double tolIn, double kpIn,
                                      double minIn, double tolDeg) {
            double h = Math.toRadians(now.headingDeg), c = Math.cos(h), s = Math.sin(h);
            double dx = goal.x - now.x, dy = goal.y - now.y;
            double eF = dx * c + dy * s, eL = -dx * s + dy * c;
            double eH = AutoField.normalizeDeg(goal.headingDeg - now.headingDeg);
            if (Math.abs(eF) <= tolIn && Math.abs(eL) <= 2 * TOL_IN && Math.abs(eH) <= tolDeg) {
                return null;
            }
            double f = axis(eF, kpIn, tolIn, CREEP_POWER, minIn);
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
            return axis(err, kp, tol, cap, MIN_POWER);
        }

        static double axis(double err, double kp, double tol, double cap, double min) {
            if (Math.abs(err) <= tol) {
                return 0;
            }
            double p = Math.min(cap, Math.max(min, Math.abs(kp * err)));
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
