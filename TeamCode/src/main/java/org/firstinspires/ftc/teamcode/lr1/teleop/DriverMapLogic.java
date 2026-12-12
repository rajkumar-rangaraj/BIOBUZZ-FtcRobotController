package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.AimGate;
import org.firstinspires.ftc.teamcode.lr1.logic.DipDetector;
import org.firstinspires.ftc.teamcode.lr1.logic.HoldToConfirm;
import org.firstinspires.ftc.teamcode.lr1.logic.ReadyGate;
import org.firstinspires.ftc.teamcode.lr1.logic.ShootInterlock;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretFaultClear;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretGuard;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The 5 Dec driver map (driver's sheet + coach answers + review round 1, README_LR1.md "TeleOp"), as pure Java: the
 * same {@link TeleOpLogic.Inputs} in and {@link TeleOpLogic.Outputs} out as {@link TeleOpLogic}, so LR1TeleOpBase can
 * run either. Unit tested + simulated (DriverMapLogicTest, DriverMapSimTest, DriverMapPedroAimTest).
 *
 * <pre>
 * One driver, gamepad 1 OR 2 (merged)   does   (6 Dec: the COMMON map - the same button does the same job in MANUAL)
 * left stick / right stick X    drive + slide FIELD-centric (robot-centric while the pose is unhealthy) / turn
 * HOLD L3                       slow drive while held
 * RT / LT (hold)                rollers IN / OUT
 * RB (hold) / LB (hold)         indexer IN (storage behind the closed blocker - also with no / an unzeroed turret) / OUT
 * RB TAP (flywheel on)          7 Dec: SHOOT ALL - feeds by itself while the blocker is open (back-off, open, feed)
 *                               until STACK EMPTY / a fault / {@link #volleyMaxS}; RB again or B = stop (blocker closes);
 *                               a gate lost pauses it. A press made with the flywheel off stays a store until released
 * D-pad (hold)                  85 % ({@link DpadDrive}), field-centric (up = away from the driver); the right stick X
 *                               still turns, the left stick is ignored; release = ramp to 0 over 0.3 s (the left
 *                               stick takes over at once); B / START = 0 at once
 * A                             scoop OUT / IN, one press (also while driving; the first press = OUT)
 * X                             AIM MODE ON: flywheel to the table RPM, turret tracks the CELL; the blocker opens by
 *                               itself when aimed + flywheel ready + every shot gate (the kicker runs by itself then)
 * B press                       AIM MODE OFF (blocker closes - feed still first; flywheel kept until BLOCKED, then
 *                               off); the turret holds where it is
 * B released within 0.4 s       turret HOME (0 = front, the mark) + clear faults (never a turret CURRENT fault: only Y)
 * HOLD B 1.5 s (alone, still)   RESET POSE: the robot is on the start mark (a long press has no tap action)
 * START tap (alone, < 1 s)      target CELL AUDIENCE <-> REAR (held longer = nothing)
 * BACK                          field-centric / robot-centric
 * R3                            driver "forward" = where the robot front points now
 * Y                             clear faults (incl. a turret CURRENT fault, TurretFaultClear rules)
 * </pre>
 * Every press is answered on the screen ({@link #lastButton()}): what it did, or exactly why it could not.
 *
 * <b>Blocker ("gate")</b> - the BlockerSequence rules with manual feeding:
 * <ul>
 *   <li>opens (BACK_OFF -> OPENING -> OPEN) only in aim mode with no interlock, the turret aimed (AimGate), the CELL
 *       inside the turret range, the turret inside the LOAD RANGE (TurretMath.inLoadRange, RB can feed), the flywheel ready for the
 *       current target with THIS loop's reading in band and a settled dip baseline, and every shot gate (speed, yaw
 *       rate, off-axis, distance >= the table's first row; beyond the last row = warning only, clamped RPM) - all of it
 *       for {@link #gateOkS} in a row, and not within {@link #closeStillS} after a BLOCK. Back-off first (ball 1 off
 *       the pin, 0.5 s timeout = FAULT; done once: while the stack is still backed off the next try skips it);
 *       readiness is checked again before RETRACT; the kicker waits for the blocker dwell;</li>
 *   <li>OPEN: the kicker runs (and SHOOT ALL feeds) only while all of that holds; a loss pauses the kicker and the indexer in
 *       the same loop, the blocker stays open for at most {@link #pauseGraceS}, then closes. Pose / range / aim mode /
 *       interlock lost = close at once. A dip (DipDetector, as ShootControl) = a ball out. A ball known at the kicker
 *       (the stack stalled there during storage) must give a dip within {@link #firstDipS} of kicker-running time,
 *       counted only once the indexer has brought the backed-off ball forward again:
 *       none = RETRACT + dwell again once, then FAULT "BLOCKER?" (closes, Y clears). RB feeding with the blocker
 *       open but less than {@link #stuckMoveTicks} of forward indexer motion for {@link #stuckS} = FAULT "FEED STUCK"
 *       (the only jam rule, also for a backed-off stack that does not come back; stays "maybe loaded"). STACK EMPTY
 *       is decided by DISTANCE: RB feeding with the blocker open has moved the indexer {@link #emptyTravelTicks()}
 *       (the whole nip -> kicker path + one ball pitch) beyond the highest position seen since the last dip, with no
 *       dip (only new forward travel counts - rocking never adds); then close, no reopen until RB or X again;</li>
 *   <li>CLOSING: kicker and indexer stopped first; BLOCK only once the kicker command, the indexer encoder AND the
 *       flywheel dips have been still for {@link #closeStillS}; both indexer directions stay off while backing off,
 *       opening, paused, closing and for {@link #closeStillS} after the BLOCK. The flywheel keeps its RPM while the
 *       blocker is out (a ball on the coasting kicker gets a real shot and its dip is still tracked).</li>
 * </ul>
 * The indexer pushes IN unless the turret angle is KNOWN to be outside the LOAD RANGE (an unknown angle - no turret, not
 * zeroed, turret fault - does not stop storing) and stops itself when the stack is packed (before MotorGuard's 0.3 s
 * stall rule; rests, then retries). On the scoop's command loop and while it swings the indexer and the rollers are
 * off; DEPLOY (judged on the state of THIS loop) is refused while RB / LB / RT is held or the blocker is not closed;
 * "balls may be inside" ({@link #stackMaybeLoaded()}: set by RB storage and RT, unknown = set at the start; cleared only
 * by STACK EMPTY) is shown, it no longer blocks the scoop. Every button held when the TeleOp starts must be released
 * first; while START is held nothing else reacts (START + A / B are Driver Station chords).
 */
public class DriverMapLogic implements TeleOpBrain {
    public enum Gate { CLOSED, BACK_OFF, OPENING, OPEN, CLOSING, FAULT_CLOSING, FAULT }

    /** open: a lost gate (aim, flywheel dip, shot gate) pauses the feed at once; the blocker closes after this */
    public double pauseGraceS = 1.0;
    /** closing: kicker, indexer and flywheel dips still this long before BLOCK (BlockerSequence.stillS) */
    public double closeStillS = 0.30;
    /** CLOSING waits for fresh stationary indexer readings at most this long, then BLOCKs anyway (a dead encoder) */
    public double closeMaxWaitS = 1.0;
    /**
     * 11 Dec: CLOSING / FAULT_CLOSING never lasts longer than this - the gate LOCKs whatever motion / dips say (the
     * reason goes to the notes). Before, "kicker / indexer / dips still for closeStillS" had no cap: a noisy encoder
     * (-20 / 0 / +20) or repeated dips could hold the gate open indefinitely
     */
    public double closeCapS = LR1Config.GATE_CLOSING_CAP_S;
    /** a ball known at the kicker must give a dip within this much kicker-RUNNING time (BlockerSequence.firstDipS) */
    public double firstDipS = 0.40;
    /** RB tap = SHOOT ALL: a volley ends at most this long after its tap (s; waiting / paused counts), then closes */
    public double volleyMaxS = 8.0;
    /** RT: roller power IN (G407 load power) */
    public static final double DEFAULT_ROLLER_IN_POWER = 0.4;
    public double rollerInPower = DEFAULT_ROLLER_IN_POWER;
    /** START released within this = a TAP (switch the target CELL); held longer = nothing (no accidental switch) */
    public double startTapMaxS = 1.0;
    /** the flywheel counts as "not turning" (shooter not connected?) after this long below 10 % of its command */
    public double flywheelDeadS = 2.0;
    /** B released within this = a TAP (turret home + clear faults); longer = consumed (pose reset hold) */
    public double bTapMaxS = 0.4;
    /** every open gate must pass this long in a row before a back-off / opening starts */
    public double gateOkS = 0.15;
    /** the stack counts as back at the kicker this close to where it was before the back-off (ticks) */
    public double returnTolTicks = 5;
    /** wait at most this long for a still stack before a back-off (RB load held meanwhile) */
    public double preBackOffMaxS = 0.4;
    /** a back-off that never shows reverse motion faults after this (dead encoder / jam) */
    public double backOffCapS = 1.2;
    /** RB feeding with the blocker open this long without stuckMoveTicks of forward motion = FEED STUCK */
    public double stuckS = 1.0;
    public double stuckMoveTicks = 5;
    /** a clean pull agreeing with the calibrated level within this (A) and rollerAgreeSpeedFrac refines it (drift) */
    public double learnMarginA = 0.15;
    public double rollerAgreeSpeedFrac = 0.10;
    /** settled = the mean speed of the last 3 readings within this share of the 3 before, and not rising. VERIFY */
    public double settleSpeedFrac = 0.04;
    /** a clean pull gives a level from its last settled readings (at least this many) */
    public int learnMinSettled = 4;
    /** the final powered reading: this much slower than this pull's settled readings = maybe loaded (at least; more
     * when the readings are noisier: 3 sigma of the settled readings' spread) */
    public double stopDipFrac = 0.10;
    /** spin-up / power-step current spike allowed over the calibrated level (A) on top of the grip threshold. VERIFY */
    public double startupAllowanceA = 0.5;
    /** after the power went on (a pull / a power step) the startup allowance applies this long (s). VERIFY */
    public double startupAllowanceS = 0.06;
    /** slack on the spin-up deficit expected from the calibrated curve (share of the free speed) */
    public double spinCapMargin = 0.05;
    /** a pull started from a reverse: the taper rule applies again after this many forward-turning readings */
    public int taperFwdReadings = 3;
    /** a gentle pull whose readings cannot be judged runs at most this long (inward rolling, s) - round 28: restored */
    public double unjudgedPullMaxS = 1.0;
    /** at most this much dwell per reading (s): a long gap between readings is not all rolling in */
    public double maxDwellCreditS = 0.1;
    /** the indexer counts as still only this long after it was last commanded / seen moving (>= 3 loops: encoder lag).
     * VERIFY */
    public double stillLagS = 0.08;
    /** ... and only after this many fresh encoder readings (loops) since then (>= encoder lag + 1). VERIFY */
    public int stillFreshReadings = 3;
    /** "turning forward" = at least this share of the nominal free speed at that power */
    public double fwdMinFrac = 0.05;
    /** runtime learning only refines the calibrated level within this band around the calibration (A, share) */
    public double calDriftA = 0.1, calDriftSpeedFrac = 0.05;
    /** spin-up: a reading this much below the free speed is judged on the current beyond the learned spin-up current */
    public double spinDeficitFrac = 0.05;

    public final TeleOpConfig cfg;
    public final FieldConstants.Alliance alliance;
    public final ShotTable table;
    public final ShotSolver solver = new ShotSolver();
    public final ScoopControl scoop;
    public final AimGate aimGate = new AimGate();
    public final TurretFaultClear turretClear = new TurretFaultClear();
    private final DipDetector dips = new DipDetector();
    private final RateEstimator yaw = new RateEstimator(0.05, true);
    /** yaw rate from the heading whenever there is one (pose set or not) - for "robot still" */
    private final RateEstimator stillYaw = new RateEstimator(0.05, true);
    private final TeleOpLogic.Outputs out = new TeleOpLogic.Outputs();
    private final HoldToConfirm poseHold;
    private TeleOpLogic.Inputs last = null;

    private FieldConstants.Cell cell = FieldConstants.Cell.AUDIENCE;
    private boolean aimMode = false, slow = false, forceRobotCentric = false, aimed = false, startChord = false;
    private boolean wasHealthy = true, wasInRange = true, packed = false, bChord = false;
    private boolean shooterFaultSeen = false;
    private final DpadDrive dpadDrive = new DpadDrive();
    private boolean backedOff = false, bTap = false, bWasAim = false, bLong = false, bPoseReset = false;
    /** turret target while aim is off and a B press is unclassified / was long (NaN = HOME) */
    private double turretHoldDeg = Double.NaN;
    /** 8 Dec bug bash (BB01 F8): B tap released while the blocker is not shut - the turret holds, HOME once CLOSED */
    private boolean homeWhenClosed = false;
    private boolean ballAtTop = false, firstDipPending = false, emptyLatch = false, stackMaybe = true;
    private boolean lastRbFeed = false;
    /** 7 Dec: SHOOT ALL (RB tap) is running; this RB press may still start one; a stopped volley keeps the gate shut */
    private boolean volley = false, rbStart = false, stopLatch = false;
    private double volleyDeadline = Double.POSITIVE_INFINITY;
    /** a SHOOT press waiting for a recoverable gate (pose) - see update(); at most this long (s) */
    public double rbPendingMaxS = 3.0;
    private boolean rbPending = false;
    /** when the RB press that starts / started the volley happened: its absolute deadline counts from it (review 2) */
    private double rbPendingUntil = Double.NaN, rbPressT = Double.NaN;
    /** why the last volley ended (null = none ended since the last RB press) */
    private String volleyEnd = null;
    private boolean volleyEndPending = false;
    // a hold control held when the TeleOp starts must be released first
    private boolean rtArmed, ltArmed, rbArmed, lbArmed, upArmed, downArmed, leftArmed, rightArmed;
    private double sticksIdleSince = Double.NaN, driveOffsetRad = 0, shooterRpmCmd = 0, turretTargetDeg = Double.NaN;
    private Gate gate = Gate.CLOSED;
    /** the "Last button" line (null = nothing pressed yet) */
    private String btnKey = null, btnText = "";
    private double flyLowSince = Double.NaN;
    private boolean flywheelDead = false;
    private double gateT = 0, lastMoveT = -1e9, lastDipT = -1e9, pausedSince = Double.NaN;
    private double idxRunSince = Double.NaN, idxStallSince = Double.NaN, lastClearT = -1e9, noteT = -1e9;
    private double lastKicker = 0, lastIndexer = 0, closedT = -1e9, packedT = -1e9, startDownT = Double.NaN, bDownT = 0;
    private double feedOkSince = Double.NaN, backOffRef = Double.NaN;
    private boolean lastRbWant = false;
    /** where the stack was when LB started reversing it (NaN = not reversed since) */
    private double lbTop = Double.NaN, stuckRef = Double.NaN, stuckFeedS = 0;
    private double topTicks = Double.NaN;
    private double preBackOffSince = Double.NaN, reverseStartT = Double.NaN;
    private double lastT = Double.NaN, kickRunS = 0;
    /** STACK EMPTY: new forward travel beyond emptyMax (the highest verified position) since the last dip */
    private double emptyTicks = 0, emptyMax = Double.NaN, emptyRollS = 0, emptyRollRawS = 0;
    private boolean lastRollersIn = false, lastRollersHealthy = true;
    private double rollerWatchUntil = -1e9, lastRollerPower = 0;
    private int grips = 0, segKey = Integer.MIN_VALUE, segAllN = 0;
    private double segAllAmps = 0;
    private boolean stopJudged = true, pullGripped = false, segSettled = false, lastRollersPulled = false;
    /** this segment's speeds (for the settle test) and its settled readings {amps, |vel|} (newest last) */
    private final java.util.ArrayDeque<Double> segVels = new java.util.ArrayDeque<>();
    private final java.util.ArrayDeque<double[]> segSettledReadings = new java.util.ArrayDeque<>();
    /** this segment's readings before it settled {amps, |vel|} (the spin-up: teaches the spin-up current) */
    /** the last powered reading after the rollers stopped {amps, |vel|, power key, age}: judged once no more arrive */
    private double[] pendingStop = null;
    private double lastLoopDt = 0.02, segStampT0 = Double.NaN;
    /** round 32: the indexer last commanded / seen moving, and last seen moving FORWARD */
    private double lastIdxMoveT = -1e9, lastIdxFwdT = -1e9;
    private int idxFreshN = 1000, idxFwdFreshN = 1000;
    /** round 35: BACK_OFF has the reported clearance and only waits for fresh readings to confirm it (no reverse power) */
    private boolean backOffVerifying = false;
    /** round 36: reverse-motion time with reverse power on, since reverse motion was first seen in this BACK_OFF */
    private double reverseActiveS = 0;
    private boolean lastTaperIn = false;
    private double lastLoopRollerVel = 0;
    /** forward-turning readings in this segment (after a reverse start: the plugging transient is over after a few) */
    private int segFwdN = 0, revFwdN = 0;
    /** the spin-up cap's time origin within the segment (round 27: where a reversal ended; 0 = the segment start) */
    private double capAge0 = 0;
    /** round 29: the read stamp of the previous roller reading (dwell credit between readings) */
    private double lastDwellReadT = Double.NaN, dwellFrom = Double.NaN, windowReadT0 = Double.NaN;
    /** round 25: a pull started while turning out (or turned out) and has not yet turned forward for real */
    private boolean reversalPending = false, pullUnjudgedTail = false;
    private boolean pendingInSettled = false;
    /** segment start (power on / step) and the speed deficit it started from; the last reading's speed */
    private double segT0 = 0, segD0 = 1, segStartVel = 0, lastSampleVel = 0;
    /** the free-running roller level per power (0.05 steps): from the pit calibration only (round 20) */
    private static final class RollerLevel {
        double amps, vel, spinK = Double.NaN, tauS = Double.NaN, deadS = 0;
        /** the pit calibration it came from (the drift band is around these) */
        double calAmps, calVel;
    }

    private final java.util.Map<Integer, RollerLevel> rollerLevels = new java.util.HashMap<>();
    /** RB was held through a STACK EMPTY: no storage feed until it is released and pressed again */
    private boolean rbNeedsRelease = false, lastHasRollers = true;
    /** roller grips (current step + speed dip), configured like IntakeControl.gripDetector */
    private final org.firstinspires.ftc.teamcode.lr1.logic.CurrentStepDetector gripDetector =
            new org.firstinspires.ftc.teamcode.lr1.logic.CurrentStepDetector();
    private int tries = 0, shots = 0;
    private String gateFault = "", interlock, note = null;
    /** review round 1: the last CLOSING-cap lock ("GATE FORCED CLOSED ... X t/s"), shown until the gate opens again */
    private String forcedClose = null;
    private int loop = 0;

    public DriverMapLogic(FieldConstants.Alliance alliance, TeleOpConfig cfg, ShotTable table) {
        this.alliance = alliance;
        this.cfg = cfg;
        this.table = table;
        this.scoop = new ScoopControl(cfg);
        this.scoop.doublePress = false;
        this.scoop.assumeStowed();                          // the robot starts with the scoop IN: first A = OUT
        this.poseHold = new HoldToConfirm(cfg.holdPoseS);
        this.gripDetector.thresholdA = cfg.gripThresholdA;
    }

    @Override
    public TeleOpLogic.Outputs update(TeleOpLogic.Inputs in) {
        TeleOpLogic.Outputs o = out;
        o.warnings.clear();
        o.rumbleMs = 0;
        o.zeroTurret = o.resetPoseToStart = o.clearFaults = o.clearTurretFault = o.rearmShooter = false;
        o.scoop = ScoopControl.Cmd.NONE;
        o.turretLimp = false;
        double t = in.t;
        double dt = Double.isNaN(lastT) ? 0 : Math.max(0, Math.min(0.1, t - lastT));
        // round 37: the REAL elapsed time (not capped) - for deadlines that must not stretch on slow loops
        double rawDt = Double.isNaN(lastT) ? 0 : Math.max(0, t - lastT);
        if (dt > 0) {
            lastLoopDt = dt;
        }
        lastT = t;
        loop++;
        if (last == null) {
            last = copyButtons(in);                        // held from INIT: no edge until released
            rtArmed = !(in.rt > 0.3);
            ltArmed = !(in.lt > 0.3);
            rbArmed = !in.rb;
            lbArmed = !in.lb;
            upArmed = !in.up;
            downArmed = !in.down;
            leftArmed = !in.left;
            rightArmed = !in.right;
        }
        rtArmed |= !(in.rt > 0.3);
        ltArmed |= !(in.lt > 0.3);
        rbArmed |= !in.rb;
        lbArmed |= !in.lb;
        upArmed |= !in.up;
        downArmed |= !in.down;
        leftArmed |= !in.left;
        rightArmed |= !in.right;
        boolean live = !in.start;                          // while START is held nothing else reacts
        boolean rt = live && rtArmed && in.rt > 0.5, lt = live && ltArmed && in.lt > 0.5;
        boolean rb = live && rbArmed && in.rb, lb = live && lbArmed && in.lb;
        boolean up = live && upArmed && in.up, down = live && downArmed && in.down;
        boolean left = live && leftArmed && in.left, right = live && rightArmed && in.right;
        boolean dpad = up || down || left || right;

        boolean healthy = in.poseHealthy && ShotSolver.finite(in.poseX, in.poseY, in.heading);
        double vx = Double.isFinite(in.vx) ? in.vx : Double.NaN, vy = Double.isFinite(in.vy) ? in.vy : Double.NaN;
        double yawRate = healthy ? yaw.update(t, in.heading) : 0;
        if (!healthy) {
            yaw.reset();
        }
        boolean sticksNeutral = DriveMath.deadband(in.lx, cfg.stickDeadband) == 0
                && DriveMath.deadband(in.ly, cfg.stickDeadband) == 0
                && DriveMath.deadband(in.rx, cfg.stickDeadband) == 0;
        boolean sticksIdle = !dpad && sticksNeutral && !dpadDrive.engaged();
        if (!sticksIdle) {
            sticksIdleSince = Double.NaN;
        } else if (Double.isNaN(sticksIdleSince)) {
            sticksIdleSince = t;
        }
        // "robot still" (review 1 #7): linear AND angular, each from the Pinpoint whenever it gives a number (pose set
        // or not); a missing one falls back to the drive having been idle for idleNoVelocityS
        boolean idleLong = sticksIdle && t - sticksIdleSince >= cfg.idleNoVelocityS;
        double stillYawRate = Double.isFinite(in.heading) ? stillYaw.update(t, in.heading) : Double.NaN;
        if (!Double.isFinite(in.heading)) {
            stillYaw.reset();
        }
        boolean linearStill = Double.isFinite(vx) && Double.isFinite(vy)
                ? Math.hypot(vx, vy) <= cfg.stillSpeedInPerS : idleLong;
        boolean angularStill = Double.isFinite(stillYawRate)
                ? Math.abs(Math.toDegrees(stillYawRate)) <= cfg.stillYawDegS : idleLong;
        boolean robotStill = sticksIdle && linearStill && angularStill;
        boolean feedHeldNow = rt || lt || rb || lb;

        // ---------- START tap (alone, < startTapMaxS) = switch the target CELL; START + another button = a Driver
        // Station chord (START + A / B = gamepad assignment): nothing ----------
        boolean otherButton = in.a || in.b || in.x || in.y || in.lb || in.rb || in.up || in.down || in.left
                || in.right || in.back || in.l3 || in.r3 || in.lt > 0.5 || in.rt > 0.5;
        if (in.start && !last.start) {
            startChord = otherButton;
            startDownT = t;
        } else if (in.start) {
            startChord |= otherButton;
        } else if (last.start && !startChord && !Double.isNaN(startDownT)) {
            if (t - startDownT <= startTapMaxS) {
                switchCell(o, t);
                button("START", "target now " + cell + " CELL (aim + flywheel use it)");
            } else {
                button("START", "held too long: nothing - TAP it to switch the CELL");
            }
        }
        if (!in.start) {
            startDownT = Double.NaN;
        }

        // ---------- B, classified once: the PRESS = AIM OFF + flywheel off (safe at once; the turret holds where it
        // is); a SHORT press (released within bTapMaxS) = turret home + clear faults (never a turret CURRENT fault:
        // only a deliberate Y may re-power the turret); a LONG press is consumed: HOLD 1.5 s alone with the robot
        // still = pose on the start mark, else nothing ----------
        boolean otherThanB = in.a || in.x || in.y || in.lb || in.rb || in.up || in.down || in.left || in.right
                || in.back || in.start || in.l3 || in.r3 || in.lt > 0.5 || in.rt > 0.5;
        if (in.b && !last.b) {
            bChord = otherThanB;
            bDownT = t;
        } else if (in.b) {
            bChord |= otherThanB;
        }
        if (live && pressed(in.b, last.b)) {
            dpadDrive.stop();                               // 8 Dec: the D-pad part stops at once (no release ramp)
            emptyLatch = false;
            stopLatch = false;
            if (volley) {
                endVolley("stopped by B");
            }
            bWasAim = aimMode;
            bTap = true;
            bLong = false;
            bPoseReset = false;
            aimMode = false;
            aimGate.reset();
            turretHoldDeg = Double.isFinite(in.turretDeg) ? in.turretDeg : TurretMath.MARK_DEG;
            o.rumbleMs = Math.max(o.rumbleMs, 150);
            button("B", (bWasAim ? "AIM OFF" : "aim already off") + ", flywheel off | release = turret home + clear"
                    + " faults, HOLD 1.5 s = pose reset");
        }
        if (bTap && (!live || t - bDownT >= bTapMaxS)) {      // also on the release frame itself
            bTap = false;                                   // a long press / a START chord: no tap action
            bLong = live;
        }
        if (bTap && !in.b) {
            bTap = false;
            boolean shut = gate == Gate.CLOSED || gate == Gate.FAULT;
            if (shut) {
                turretHoldDeg = Double.NaN;                 // turret HOME
            } else {
                homeWhenClosed = true;                      // the turret holds until the blocker is shut, then HOME
            }
            String cleared = clearFaults(in, o, t, feedHeldNow, false);
            String home = in.turretZeroed && in.turretFault == null ? (shut ? "turret home"
                    : "turret home once the blocker is shut")
                    : "turret stays (" + turretWhy(in) + (in.turretFault != null ? " - Y clears" : "") + ")";
            button("B", (bWasAim ? "AIM OFF" : "aim already off") + ", flywheel off, " + home + ", " + cleared);
        }
        if (poseHold.update(t, live && in.b && !bChord, robotStill)) {
            o.resetPoseToStart = true;
            driveOffsetRad = 0;
            yaw.reset();
            stillYaw.reset();
            aimGate.reset();
            o.rumbleMs = Math.max(o.rumbleMs, 300);
            note(t, "POSE RESET: robot on the start mark");
            button("B hold", "POSE RESET: the robot is on the start mark (turret stays - tap B = home)");
            bPoseReset = true;
        }
        if (bLong && !in.b) {
            bLong = false;                                  // released: say what really happened
            if (!bPoseReset) {
                button("B", (bWasAim ? "AIM OFF" : "aim already off") + "; too long for a tap - turret held, pose"
                        + " not reset (hold STILL 1.5 s to reset, tap < 0.4 s = home + clear faults)");
            }
        }
        if (live && in.b && !bChord && !robotStill && t - bDownT >= 0.3) {   // a held B, not a tap while driving
            note(t, "B hold: robot moving / turning - pose reset waits until it is STILL");
        }

        // 8 Dec: a NEW shooter fault takes the "Last button" line with its diagnosis (Y re-arms the guard)
        if (in.shooterFault != null && !shooterFaultSeen) {
            button("SHOOTER FAULT", ManualLogic.shooterFaultText(in));
        }
        shooterFaultSeen = in.shooterFault != null;

        // ---------- taps ----------
        if (live && pressed(in.x, last.x)) {
            emptyLatch = false;
            stopLatch = false;
            if (!aimMode) {
                aimMode = true;
                aimGate.reset();
                o.rumbleMs = Math.max(o.rumbleMs, 150);
            }
            turretHoldDeg = Double.NaN;
            homeWhenClosed = false;
            button("X", "AIM ON");                          // the reason it cannot aim is added every loop
        }
        // 7 Dec: RB TAP = SHOOT ALL with the flywheel on; RB again = stop (the stop press stores nothing either)
        if (live && pressed(in.rb, last.rb) && rbArmed) {
            if (volley) {
                endVolley("stopped by RB");
                stopLatch = true;                           // the blocker closes, no reopen until RB / X again
                rbNeedsRelease = true;
                rbStart = false;
                o.rumbleMs = Math.max(o.rumbleMs, 150);
            } else {
                emptyLatch = false;
                stopLatch = false;
                rbStart = true;
                rbPressT = t;
                volleyEnd = null;
            }
        }
        if (!in.rb) {
            rbStart = false;                                // a released press can no longer start a volley
        }
        slow = live && in.l3;                               // 6 Dec: HOLD L3 = slow (as MANUAL)
        if (live && pressed(in.l3, last.l3)) {
            button("L3", "SLOW drive while held");
        }
        if (live && pressed(in.r3, last.r3)) {
            if (Double.isFinite(in.heading)) {
                driveOffsetRad = in.heading - FieldConstants.driverForwardRad(alliance);
                o.rumbleMs = Math.max(o.rumbleMs, 200);
                note(t, "R3: driver forward = robot front now");
                button("R3", "forward reset: stick up now = where the robot points"
                        + (healthy && !forceRobotCentric ? "" : " (used when FIELD-centric)"));
            } else {
                note(t, "R3: no heading - not reset");
                button("R3", "can't: no heading (Pinpoint missing?)");
            }
        }
        if (live && pressed(in.back, last.back)) {
            forceRobotCentric = !forceRobotCentric;
            button("BACK", forceRobotCentric ? "now ROBOT-centric: stick up = where the robot points"
                    : "now FIELD-centric: stick up = away from you"
                    + (healthy ? "" : " (no pose yet: ROBOT-centric until the pose is set)"));
        }
        if (live && pressed(in.y, last.y)) {
            button("Y", clearFaults(in, o, t, feedHeldNow, true));
        }
        if (dpad && !(last.up || last.down || last.left || last.right)) {
            button("D-pad", "drive 85 %, right stick turns (release = 0.3 s ramp to stop)");
        }

        // ---------- localization + shot solution (Pinpoint / Pedro pose; no tag needed) ----------
        if (wasHealthy && !healthy) {
            o.rumbleMs = Math.max(o.rumbleMs, 500);
        }
        wasHealthy = healthy;
        if (healthy) {
            solver.solve(in.poseX, in.poseY, in.heading, vx, vy, yawRate, FieldConstants.cell(alliance, cell), table,
                    cfg, 0);
        } else {
            solver.solve(Double.NaN, Double.NaN, Double.NaN, 0, 0, 0, null, table, cfg, 0);
        }

        // ---------- drive ----------
        o.fieldCentric = healthy && !forceRobotCentric;
        double frameHeading = in.heading - driveOffsetRad, driverFwd = FieldConstants.driverForwardRad(alliance);
        // 8 Dec: D-pad = 85 % + right stick X turn; release = 0.3 s ramp (the left stick takes over); START = stop
        if (!live) {
            dpadDrive.stop();
        }
        boolean leftStick = DriveMath.deadband(in.lx, cfg.stickDeadband) != 0
                || DriveMath.deadband(in.ly, cfg.stickDeadband) != 0;
        dpadDrive.update(t, up, down, left, right, in.up || in.down || in.left || in.right, leftStick);
        if (dpadDrive.engaged()) {
            double[] p = dpadDrive.powers(in.rx, o.fieldCentric, frameHeading, driverFwd, cfg);
            System.arraycopy(p, 0, o.drive, 0, 4);
        } else {
            double[] d = DriveMath.drive(in.lx, in.ly, in.rx, o.fieldCentric, frameHeading, driverFwd, slow, cfg);
            System.arraycopy(d, 0, o.drive, 0, 4);
        }

        // ---------- rollers: health + GRIPS by sensor (before the scoop: they count for this loop's A press) ----------
        boolean rollersHealthy = in.hasRollers && in.rollerFault == null;
        lastHasRollers = in.hasRollers;
        if (rollersHealthy != lastRollersHealthy && in.hasRollers) {
            // the rollers fault (a JAM mid-pull: a ball may be stuck in their grip) or work again (what was counted
            // without them is void): maybe loaded, a new STACK EMPTY window
            markGrip();
        }
        lastRollersHealthy = rollersHealthy;
        // did they really pull IN last loop? the output after their MotorGuard (0 while it is OFF / retrying) when the
        // OpMode gives it, else our command ("turning in" for the dwell: see sampleTurningIn - round 23: a finite
        // POSITIVE speed of at least half the free speed, round 28: by the sample's own power and speed)
        double pulledPower = Double.isFinite(in.rollerApplied) ? in.rollerApplied : lastRollerPower;
        boolean rollersPulled = pulledPower > 0;
        // GRIPS (as IntakeControl): roller current step + speed dip while they pull IN (gentle pull or RT), watched for
        // two detector windows after they stop. A grip = a ball in the robot: "maybe loaded", and the STACK EMPTY window
        // (incl. the gentle pull) starts again, so the pull runs gripToNipS after the LAST grip.
        // ONE consistent sample: current, speed and the power applied when they were read (the OpMode reads them BEFORE
        // its new write). Without a paired speed the loop-start speed is used only if the power did not change, else
        // the sample is skipped. Only INWARD samples (power > 0) go to the detector; a reverse one ends the watch.
        double samplePower = Double.isFinite(in.rollerAmpsPower) ? in.rollerAmpsPower : pulledPower;
        // round 21 #2: its age from when it was READ and when that command went on (the OpMode's stamps), else the loop
        boolean stamped = Double.isFinite(in.rollerAmpsT) && Double.isFinite(in.rollerAmpsSegT0);
        // round 23: a stamped reading without its own paired speed (acquired too far apart) is not judged - the
        // loop-start speed is NOT a substitute for it
        double sampleVel = Double.isFinite(in.rollerSampleVel) ? in.rollerSampleVel
                : !stamped && samplePower == pulledPower ? in.rollerVel : Double.NaN;
        // round 21 #4: only an EJECT (reverse) SAMPLE ends the watch - an inward sample that arrives when the output is
        // already reversed is still judged (it was taken while pulling in); eject samples never count
        if (samplePower < 0) {
            rollerWatchUntil = -1e9;
        }
        boolean sampleOk = samplePower > 0 && Double.isFinite(in.rollerAmps) && Double.isFinite(sampleVel);
        // round 21 #1: a reading belongs to the COMMANDED power it was taken under (a MotorGuard taper changes only
        // the applied power: no new segment, no new startup allowance, judged against the commanded power's level)
        double keyPower = Double.isFinite(in.rollerAmpsCmd) && in.rollerAmpsCmd > 0 ? in.rollerAmpsCmd : samplePower;
        if (sampleOk && sampleVel < 0) {
            // round 27: only a CLEARLY outward reading (beyond the forward threshold) is turning out; a small negative
            // one (encoder jitter at a standstill) is a standing rotor - judged at speed 0
            RollerLevel rlv = rollerLevels.get(powerKey(keyPower));
            double outThr = fwdMinFrac * (rlv != null ? rlv.vel : keyPower * LR1Config.freeTicksPerS(LR1Config.ROLLERS));
            if (sampleVel >= -outThr) {
                sampleVel = 0;
            } else {
                // still turning OUT after a reverse (LT): the reversing current is no grip, nothing can be gripped yet
                sampleOk = false;
                gripDetector.reset();
                reversalPending = true;                     // round 25: until real forward readings arrive
                revFwdN = 0;
                if (segFwdN == 0) {
                    segStartVel = Math.min(segStartVel, sampleVel);   // round 26: THIS segment reverses (no cap)
                }
            }
        }
        double absVel = Math.abs(sampleVel);
        int key = powerKey(keyPower);
        double thr = gripDetector.thresholdA;
        // round 25: an INWARD powered reading with a current but no paired speed cannot be judged = UNKNOWN, so
        // conservative: "maybe loaded" at once (before this loop's scoop press); the pull's tail stays unresolved until
        // a later judged reading of it arrives - if its readings end (or a new pull starts) first: a grip window
        // restart. After the spin-up, current over the level + a threshold is a grip outright (current alone can only
        // err toward a grip)
        boolean unjudgedIn = samplePower > 0 && Double.isFinite(in.rollerAmps) && !Double.isFinite(sampleVel);
        double dwellVel = Double.isFinite(sampleVel) ? sampleVel : unjudgedIn ? in.rollerVel : Double.NaN;
        boolean sampleTurningIn = samplePower > 0 && Double.isFinite(dwellVel)
                && dwellVel >= 0.5 * samplePower * LR1Config.freeTicksPerS(LR1Config.ROLLERS);
        double dwellCredit = dt;
        if (stamped) {
            boolean newReading = in.rollerAmpsT != lastDwellReadT;
            double from = Double.isFinite(lastDwellReadT) ? Math.max(lastDwellReadT, in.rollerAmpsSegT0)
                    : in.rollerAmpsSegT0;
            dwellCredit = newReading ? Math.max(0, Math.min(maxDwellCreditS, in.rollerAmpsT - from)) : 0;
            dwellFrom = from;
            lastDwellReadT = in.rollerAmpsT;
        }
        if (unjudgedIn) {
            stackMaybe = true;
            pullUnjudgedTail = true;
            RollerLevel ulv = rollerLevels.get(key);
            double uage = stamped ? in.rollerAmpsT - in.rollerAmpsSegT0 : t - segT0;
            if (ulv != null && Double.isFinite(ulv.tauS)
                    && uage > ulv.deadS + startupAllowanceS + 3 * ulv.tauS && in.rollerAmps - ulv.amps > thr) {
                rollerGrip();
            }
        } else if (sampleOk && !(rollersPulled && !lastRollersPulled)) {
            pullUnjudgedTail = false;                       // a later judged reading of the same pull
        }
        if (pullUnjudgedTail && ((rollersPulled && !lastRollersPulled) || (!rollersPulled && !unjudgedIn && !sampleOk))) {
            // the pull's readings ended unjudged: unknown = maybe a grip. Rounds 26 / 27: restart only the DISTANCE
            // (and the clean dwell) - not the inward rolling time: the gentle pull runs only until gripToNipS of inward
            // rolling in this window (an interrupted one resumes on the next RB press), then the window can close the
            // blocker ("roller readings not judged") while staying "maybe loaded"
            stackMaybe = true;
            emptyTicks = 0;
            emptyMax = Double.NaN;
            emptyRollS = 0;
            // (round 27: the inward rolling time so far is kept - an interrupted pull resumes on the next RB press;
            // round 28: it runs until the clean dwell is met or unjudgedPullMaxS of inward rolling)
            pullUnjudgedTail = false;
        }
        // round 20: the stop judgement runs on the LAST powered reading of the pull: once no further powered reading
        // arrives (or a new pull starts) - delayed readings taken under power are watched like the pull's own
        if (pendingStop != null && (rollersPulled || !sampleOk)) {
            judgeStop(pendingStop, thr);
            pendingStop = null;
            stopJudged = true;
        }
        if (rollersPulled && !lastRollersPulled) {
            // a NEW pull (as soon as power is applied, before its first paired reading): a fresh segment
            // (its start speed: the speed read the loop BEFORE - this loop's read already has a loop of power in it)
            // (round 28: only CLEARLY turning out counts as a reversal - a small negative speed is a standing rotor)
            int pullKey = powerKey(lastRollerPower > 0 ? lastRollerPower : pulledPower);
            RollerLevel plv = rollerLevels.get(pullKey);
            double pullOut = fwdMinFrac * (plv != null ? plv.vel : pullKey / 20.0 * LR1Config.freeTicksPerS(LR1Config.ROLLERS));
            boolean startsOut = lastLoopRollerVel < -pullOut;
            newRollerSegment(pullKey, t, startsOut ? lastLoopRollerVel : Math.max(0, lastLoopRollerVel));
            gripDetector.reset();                           // never a step against the previous pull's readings
            reversalPending = startsOut;                    // starting while still turning out: the plugging transient
            revFwdN = 0;
            pullGripped = false;
            stopJudged = false;
            pendingStop = null;
        }
        if (!rollersPulled && lastRollersPulled) {
            learnFromPull();                                // a CLEAN pull refines the calibrated level (drift only)
        }
        lastRollersPulled = rollersPulled;
        boolean postStop = sampleOk && !rollersPulled && !stopJudged;
        boolean watchGrips = (rollersPulled || t <= rollerWatchUntil || sampleOk) && samplePower >= 0;
        boolean gripSuspected = false;
        // round 24: did THIS pull give a judged reading this loop (current + its own paired speed, inward)? Only such
        // loops earn the clean inward dwell
        boolean judgedIn = false;
        if (watchGrips && sampleOk) {
            judgedIn = true;                                // round 28: by the sample's own (stamped) power
            if (key != segKey || (stamped && Double.isFinite(segStampT0) && in.rollerAmpsSegT0 != segStampT0)) {
                // a power step / a new command: settle again (round 25: an unresolved reversal stays a reversal)
                newRollerSegment(key, t - dt, reversalPending ? Math.min(-1e-6, segStartVel) : lastSampleVel);
            }
            if (stamped && Double.isNaN(segStampT0)) {
                segStampT0 = in.rollerAmpsSegT0;
            }
            segAllN++;
            segAllAmps += in.rollerAmps;
            if (sampleVel > fwdMinFrac * keyPower * LR1Config.freeTicksPerS(LR1Config.ROLLERS)) {
                segFwdN++;                                  // really turning forward (round 24: not standing)
                if (++revFwdN >= taperFwdReadings && reversalPending) {
                    reversalPending = false;                // the reversal transient is over:
                    segStartVel = sampleVel;                // round 27: the from-rest spin-up cap applies again, from
                    capAge0 = stamped ? in.rollerAmpsT - in.rollerAmpsSegT0 : t - segT0;   // here, at this speed
                }
            }
            segVels.addLast(absVel);
            while (segVels.size() > 6) {
                segVels.removeFirst();
            }
            if (!segSettled && segVels.size() == 6) {
                // settled: the mean speed of the last 3 readings within settleSpeedFrac of the 3 before AND not rising
                // (window means, not single readings: robust to a few % of speed noise)
                double m0 = 0, m1 = 0;
                int i = 0;
                for (double v : segVels) {
                    if (i++ < 3) {
                        m0 += v / 3;
                    } else {
                        m1 += v / 3;
                    }
                }
                segSettled = m1 - m0 <= 0.5 * settleSpeedFrac * m0 && m0 - m1 <= settleSpeedFrac * m0;
            }
            // judged against the CALIBRATED level for this power (round 20: the pit calibration, refined only within a
            // small drift band): the current beyond it AND beyond the calibrated spin-up current for this speed - the
            // deficit used is capped by the calibrated spin-up curve at this time since the power went on, so a ball's
            // slow-down is not explained away as spin-up. The first startupAllowanceS after power-on: + the allowance
            double age = stamped ? in.rollerAmpsT - in.rollerAmpsSegT0 : t - segT0;
            RollerLevel lv = rollerLevels.get(key);
            double excess = lv == null ? Double.NaN : spinExcess(lv, in.rollerAmps, absVel, age, stamped);
            // the allowance: the calibrated dead time + startupAllowanceS after the command went on
            boolean startup = age <= (lv == null ? 0 : lv.deadS) + startupAllowanceS + 1e-9;
            gripDetector.requireVelDip = true;
            boolean edge = gripDetector.update(t, in.rollerAmps, absVel);
            boolean grip;
            if (segSettled) {
                // a detector edge, or a reading a threshold over the calibrated level (+ spin-up): never a reference
                grip = edge || excess > thr;
                if (!grip) {
                    segSettledReadings.addLast(new double[]{in.rollerAmps, absVel});
                    while (segSettledReadings.size() > 8) {
                        segSettledReadings.removeFirst();
                    }
                }
                pendingInSettled = postStop && !grip;
                gripSuspected = Double.isFinite(gripDetector.step()) && gripDetector.step() > 0.5 * thr;
            } else {
                // an edge (current step AND speed dip - a spin-up gives no dip) before the speed settled is kept when
                // over the expected transient (calibrated level + the allowance) or there is no level to judge
                grip = (edge && (lv == null || in.rollerAmps - lv.amps > startupAllowanceA))
                        || excess > (startup ? thr + startupAllowanceA : thr);
                pendingInSettled = false;
            }
            if (grip) {
                rollerGrip();
            }
            lastSampleVel = absVel;
            if (postStop) {
                pendingStop = new double[]{in.rollerAmps, absVel, key, age, stamped ? 1 : 0};
            }
        } else if (!watchGrips) {
            gripDetector.reset();
        }
        if (rollersPulled) {
            rollerWatchUntil = t + 2 * gripDetector.windowS;
        }
        // a grip may be starting (the current already rose half a threshold, settled): keep the gentle pull running and
        // count no STACK EMPTY credit until the detector has decided; seen after the rollers stopped = a grip
        if (gripSuspected && !rollersPulled) {
            rollerGrip();
        }
        // rounds 21 / 22: the roller MotorGuard TAPERED because of a reading taken during a forward GENTLE pull (its
        // own commanded + applied power, turning in, the pull not started from a reverse; the calibrated peak stays
        // rollerTaperMarginA below the taper): the taper hides the grip's current - conservatively a grip. (RT means
        // "maybe loaded" anyway; a spin-up from a reverse - eject, then intake - tapers on its own plugging current)
        boolean taperIn = in.rollerTaper && sampleOk && key == powerKey(cfg.feedRollerPower) && samplePower > 0
                && sampleVel >= 0 && !reversalPending;      // rounds 23-25: only the reversal transient is exempt
        if (taperIn && !lastTaperIn) {
            rollerGrip();
        }
        lastTaperIn = taperIn;
        lastLoopRollerVel = Double.isFinite(in.rollerVel) ? in.rollerVel : 0;      // signed: a reverse start

        // ---------- scoop (before the feed: its command loop and the whole swing stop the indexer + rollers) ----------
        // 6 Dec: A = out / in with ONE press, like MANUAL; "balls may be inside" is only shown (it can be cleared only by
        // a STACK EMPTY of the shooting path, so with no turret / shooter the scoop was locked)
        boolean scoopBusy = false;
        boolean aPress = live && pressed(in.a, last.a);
        if (aPress && !in.hasScoop) {
            button("A", "can't: scoop not configured (servo 'scoop' in the Driver Station config)");
        }
        if (in.hasScoop) {
            ScoopControl.Cmd adv = scoop.advance(t);        // STOWING -> STOWED etc. first: judge the press on THIS state
            boolean press = aPress;
            boolean deployNext = scoop.state() == ScoopControl.State.STOWED;
            if (press && deployNext && (rb || lb || rt)) {
                press = false;
                note(t, "SCOOP: release RB / LB / RT first");
                button("A", "can't put the scoop OUT: release RB / LB / RT first");
            }
            ScoopControl.Cmd cmd = scoop.update(t, press, 0, gate != Gate.CLOSED && gate != Gate.FAULT, true, false);
            if (press) {
                button("A", cmd == ScoopControl.Cmd.DEPLOY ? "scoop OUT (down)"
                        + (stackMaybe ? " - balls may be inside: watch the stack" : "")
                        : cmd == ScoopControl.Cmd.STOW ? "scoop IN (up)"
                        : "can't: " + scoop.refused().replace("SCOOP: ", ""));
            }
            o.scoop = cmd != ScoopControl.Cmd.NONE ? cmd : adv;
            scoopBusy = scoop.moving() || o.scoop == ScoopControl.Cmd.DEPLOY || o.scoop == ScoopControl.Cmd.STOW;
        }

        // ---------- interlocks ----------
        interlock = ShootInterlock.reason(in.hasBlocker, in.hasKicker, in.hasIndexer, in.hasShooter, in.hasTurret,
                in.turretZeroed, in.turretFault, in.shooterFault, in.indexerFault);
        // a device / zero / fault interlock (not the pose or the scoop, which only pause a volley)
        String deviceInterlock = interlock;
        if (interlock == null && !healthy) {
            interlock = "NO SHOOTING: pose unhealthy / not set (HOLD B 1.5 s on the start mark = pose reset)";
        }
        if (interlock == null && scoop.moving()) {
            interlock = "NO SHOOTING: scoop moving";
        }
        if (interlock == null && in.rollerFault != null) {
            // 8 Dec bug bash (BB01 F5): a roller JAM also closes an idle OPEN gate (feed stops first) - then Y can clear
            interlock = "NO SHOOTING: roller JAM - release RT / LT, Y clears once the blocker is shut";
        }

        if (homeWhenClosed && (gate == Gate.CLOSED || gate == Gate.FAULT)) {
            homeWhenClosed = false;
            turretHoldDeg = Double.NaN;                     // the blocker is shut now: turret HOME
        }
        // ---------- turret: aim mode = track the CELL; else HOME (the mark, 0 = front). Never before the zero ----------
        boolean turretOk = in.turretZeroed && Double.isFinite(in.turretDeg) && in.turretFault == null;
        double wantedDeg = Double.NaN, ff = 0;
        if (aimMode && healthy) {
            wantedDeg = solver.turretWantedDeg;
            turretTargetDeg = TurretMath.legalAim(solver.turretWantedDeg, in.turretDeg);   // a POSITION from here
            if (solver.turretInRange) {
                ff = cfg.turretKv * solver.turretRateDegS;
            } else if (Double.isFinite(in.turretDeg)) {
                // outside the range: wait at the soft limit on the turret's own side of the centre (no -90 <-> +90 flips)
                turretTargetDeg = in.turretDeg <= TurretMath.CENTER_DEG ? TurretMath.MIN_DEG : TurretMath.MAX_DEG;
            }
        } else {
            // HOME, except while a B press is not yet classified / after a long B: hold where it is
            turretTargetDeg = Double.isFinite(turretHoldDeg) ? turretHoldDeg : TurretMath.MARK_DEG;
        }
        o.turretPower = turretOk ? TurretMath.seekPower(in.turretDeg, turretTargetDeg, cfg.turretKp) + ff : 0;
        if (!Double.isFinite(o.turretPower)) {
            o.turretPower = 0;
        }
        aimed = turretOk && Double.isFinite(wantedDeg)
                && aimGate.update(t, in.turretDeg, in.turretDeg + TurretMath.wrap180(wantedDeg - in.turretDeg));
        if (!turretOk || !Double.isFinite(wantedDeg)) {
            aimGate.reset();
        }
        boolean inRange = healthy && solver.turretInRange;
        if (aimMode && healthy && wasInRange && !inRange) {
            o.rumbleMs = Math.max(o.rumbleMs, 300);
        }
        wasInRange = !(aimMode && healthy) || inRange;
        boolean loadRange = turretOk && cfg.inLoadRange(in.turretDeg);

        // ---------- flywheel: aim mode = table RPM for the pose distance, else 0 ----------
        double wantRpm = aimMode && healthy && in.hasShooter && in.shooterFault == null ? solver.rpm : 0;
        if (!Double.isFinite(wantRpm) || wantRpm < 0) {
            wantRpm = 0;
        }
        // B / pose lost / out of range while the blocker is open: the flywheel keeps its RPM until BLOCKED - a ball
        // still on the coasting kicker gets a real shot and its dip is still seen (CLOSING waits for it)
        boolean blockerOut = gate == Gate.OPENING || gate == Gate.OPEN || gate == Gate.CLOSING
                || gate == Gate.FAULT_CLOSING;
        if (wantRpm == 0 && blockerOut && in.hasShooter && in.shooterFault == null) {
            wantRpm = shooterRpmCmd;
        }
        if (wantRpm == 0 || shooterRpmCmd == 0 || Math.abs(wantRpm - shooterRpmCmd) >= cfg.rpmUpdateStep) {
            shooterRpmCmd = Math.min(LR1Config.SHOOTER_MAX_RPM, wantRpm);
        }
        o.shooterRpm = shooterRpmCmd;
        if (shooterRpmCmd > 0 && !(in.shooterRpm >= 0.1 * shooterRpmCmd)) {
            if (Double.isNaN(flyLowSince)) {
                flyLowSince = t;
            }
        } else {
            flyLowSince = Double.NaN;
        }
        flywheelDead = !Double.isNaN(flyLowSince) && t - flyLowSince >= flywheelDeadS;
        boolean rpmOk = Double.isFinite(in.shooterRpm) && shooterRpmCmd > 0;
        // a ball out = a credible dip while the kicker ran (as ShootControl); every sample goes to the detector
        boolean dip = dips.update(t, in.shooterRpm, lastKicker != 0, shooterRpmCmd) && rpmOk;
        if (dip) {
            lastDipT = t;
            ballAtTop = false;
            shots++;
        }
        // ready for the target commanded NOW, and THIS loop's reading in band (the gate ran on last loop's sample)
        boolean readyNow = in.shooterReady && in.shooterFault == null && rpmOk
                && Math.abs(in.shooterTargetRpm - shooterRpmCmd) < 0.5
                && ReadyGate.shooterInBand(in.shooterRpm, shooterRpmCmd);

        // ---------- shot gates (review 1 #2) ----------
        boolean tooClose = healthy && (solver.distanceIn < table.minDistance()
                || solver.realDistanceIn < table.minDistance());
        boolean shotGeomOk = healthy && solver.speedOk && solver.yawOk && solver.offAxisOk && !tooClose;

        // ---------- SHOOT ALL (7 Dec): an RB PRESS with the flywheel on starts a volley (a press made with it off stays
        // a store until released); it feeds by itself while the gate is open, pauses while a gate fails ----------
        boolean flywheelOn = aimMode && shooterRpmCmd > 0;
        // review (bug bash round 1): an RB press with aim on while a RECOVERABLE gate is down (pose briefly unhealthy ->
        // RPM 0) stays a pending SHOOT request while RB is held, for at most rbPendingMaxS; a fault / aim off / release
        // cancels it. Meanwhile RB stores as any press made with the flywheel off
        if (rbStart && rb && !lb && aimMode && !flywheelOn && !volley && deviceInterlock == null
                && in.rollerFault == null) {
            rbPending = true;
            rbPendingUntil = t + rbPendingMaxS;
        }
        if (rbPending && (!rb || lb || !aimMode || volley || t > rbPendingUntil || deviceInterlock != null
                || in.rollerFault != null)) {
            rbPending = false;
        }
        if ((rbStart || rbPending) && rb && !lb && flywheelOn && !volley) {
            rbPending = false;
            volley = true;
            rbNeedsRelease = true;                          // a SHOOT press never stores, until released
            // absolute from the PRESS (also a pending press promoted later): also while it waits for / lost the gates
            volleyDeadline = (Double.isNaN(rbPressT) ? t : rbPressT) + volleyMaxS;
            volleyEnd = null;
            emptyLatch = false;
            stopLatch = false;
            o.rumbleMs = Math.max(o.rumbleMs, 100);
        }
        rbStart = false;                                    // only the press loop itself decides store vs shoot
        if (volley && !aimMode) {
            endVolley("aim off");
        } else if (volley && (deviceInterlock != null || in.rollerFault != null)) {
            // ANY fault ENDS the volley: clearing it (Y) never resumes it - only a fresh RB tap does
            endVolley("fault: " + (deviceInterlock != null ? deviceInterlock : in.rollerFault));
            stopLatch = true;
            rbNeedsRelease = in.rb;
        } else if (volley && t >= volleyDeadline) {
            endVolley(String.format(Locale.US, "max time %.0f s", volleyMaxS));
            stopLatch = true;
            note(t, "SHOOT ALL: max time - blocker closes (RB / X again)");
        }

        // ---------- blocker gate ----------
        boolean keepOpen = aimMode && interlock == null && aimed && inRange && loadRange && !emptyLatch && !stopLatch;
        boolean hardClose = !(aimMode && interlock == null && inRange);
        boolean feedOk = keepOpen && readyNow && shotGeomOk && dips.baselineValid() && !dip;
        boolean idxMoving = Double.isFinite(in.idxVel) && Math.abs(in.idxVel) >= cfg.idxStillTicksPerS;   // 11 Dec: 45, not 20
        if (lastKicker != 0 || lastIndexer != 0 || idxMoving) {
            lastMoveT = t;
        }
        // round 32: "still" must outlast the encoder lag - the indexer commanded or seen moving within stillLagS is not
        // still, even if its (late) reading says 0; forward motion seen within stillLagS = still advancing
        if (lastIndexer != 0 || idxMoving || !Double.isFinite(in.idxVel)) {
            lastIdxMoveT = t;
            idxFreshN = 0;
        } else {
            idxFreshN++;                                    // round 33: one more fresh (post-command) encoder reading
        }
        if (Double.isFinite(in.idxVel) && in.idxVel > cfg.idxStillTicksPerS) {
            lastIdxFwdT = t;
        }
        // round 34: fresh readings since the last FORWARD command / forward motion (a reverse back-off command does not
        // reset it: those readings are fresh evidence that nothing advances any more)
        if (lastIndexer > 0 || !Double.isFinite(in.idxVel) || in.idxVel > cfg.idxStillTicksPerS) {
            idxFwdFreshN = 0;
        } else {
            idxFwdFreshN++;
        }
        // round 33: AND enough FRESH encoder readings since then - a single long loop must not stand in for the
        // readings still queued from before the command stopped (encoder lag)
        boolean idxStill = t - lastIdxMoveT >= stillLagS && idxFreshN >= stillFreshReadings;
        // after a back-off the top ball is out of the kicker's reach until the indexer brought the stack back to where
        // it was before the back-off (backOffRef, kept across aborted tries: only the rest is ever reversed)
        // Cleared only by a VERIFIED forward recovery: never during a back-off (its first readings can be unchanged -
        // a one-loop-old encoder, a motor still spinning up), and only after the indexer was driven forward
        boolean forwardNow = gate != Gate.BACK_OFF && lastIndexer > 0 && Double.isFinite(in.idxTicks);
        if (forwardNow && Double.isFinite(backOffRef) && in.idxTicks >= backOffRef - returnTolTicks) {
            backedOff = false;
            backOffRef = Double.NaN;
        }
        if (forwardNow && Double.isFinite(lbTop) && in.idxTicks >= lbTop - returnTolTicks) {
            lbTop = Double.NaN;                             // the stack is back where LB took it from
        }
        // "a ball at the kicker" came from a stall at topTicks; a stack that went clearly past that place (not backed
        // off) proves the stall was not at the kicker (or that ball has gone): no first-dip demand for it
        if (ballAtTop && !backedOff && Double.isFinite(topTicks) && Double.isFinite(in.idxTicks)
                && in.idxTicks > topTicks + returnTolTicks) {
            ballAtTop = false;
            firstDipPending = false;
        }
        // FEED STUCK (simple, no history): RB feeding with the blocker open and the indexer has not moved forward
        // stuckMoveTicks within stuckS of that commanded feeding (the window restarts on real motion or when the feed
        // command stops)
        if (gate == Gate.OPEN && lastRbWant && Double.isFinite(in.idxTicks)) {
            if (Double.isNaN(stuckRef) || in.idxTicks - stuckRef >= stuckMoveTicks) {
                stuckRef = in.idxTicks;
                stuckFeedS = 0;
            } else {
                stuckFeedS += rawDt;                        // (round 38: real elapsed time, uncapped)
            }
        } else {
            stuckRef = Double.NaN;
            stuckFeedS = 0;
        }
        boolean ballReachable = !backedOff;
        if (gate == Gate.OPEN && lastKicker != 0 && ballReachable) {
            kickRunS += rawDt;                              // the first-dip clock runs only while a ball can leave
                                                            // (round 38: real elapsed time, uncapped)
        }
        // RT intake this loop (decided BEFORE the STACK EMPTY check): a new ball may come in behind the stack
        boolean rollersOk = rollersHealthy && !scoopBusy;
        boolean rtIntake = rollersOk && rt && !lt;
        boolean ltEject = rollersOk && lt && !rt;           // round 25: this loop will command eject
        if (rtIntake) {
            resetEmpty();
        }
        // round 24: the rollers really pushing OUT (LT eject applied): a ball may have moved - a new window, incl. a
        // fresh full gentle pull
        if (pulledPower < 0) {
            resetEmpty();
        }
        // round 30: the dwell credit belongs to the SAMPLE - a reading of a GENTLE pull (its own commanded power, taken
        // under inward power, turning in) is credited once, by its own read interval, even when it arrives after RB
        // was released (the window's own reset rules still apply: a new window starts at 0)
        // (round 31: only an interval that started after the window's last reset - a reading whose interval began
        // before it, e.g. around an RT tap, earns nothing in the new window)
        boolean inWindow = !stamped || !Double.isFinite(windowReadT0) || dwellFrom > windowReadT0;
        if (sampleTurningIn && inWindow && key == powerKey(cfg.feedRollerPower)
                && (gate == Gate.OPEN || gate == Gate.CLOSING)) {
            emptyRollRawS += dwellCredit;                   // turning in (judged or not)
            if (judgedIn) {
                emptyRollS += dwellCredit;                  // round 24: CLEAN dwell - only judged readings
            }
        }
        // STACK EMPTY by distance: only travel beyond the highest verified position counts (RB feeding, back at the
        // kicker, not below where LB took the stack from); any rocking / standing still adds nothing. A ball left in
        // the rollers' grip: the distance only starts counting once the rollers have run gripToNipS in this window
        // (RB with the blocker open runs them in gently), so such a ball is at the nip before the window counts
        if (gate == Gate.OPEN && lastRbFeed && ballReachable && Double.isNaN(lbTop) && Double.isFinite(in.idxTicks)) {
            // round 28: dwell is credited to the powered interval that produced the SAMPLE: a reading taken under inward
            // power while turning in (its own paired speed, else - unjudged - the loop speed) earns raw dwell, a judged
            // one also the clean dwell - even when it arrives after the rollers were switched off; a loop whose reading
            // still belongs to the unpowered interval earns neither
            // round 29: the credit is the time between this reading's own READ stamp and the previous reading's (or the
            // start of its powered segment, whichever is later) - not the loop time: a stalled loop after the shutoff
            // adds nothing (unstamped readings: the loop time)
            // NO rollers at all: nothing can be in their grip - the wait counts as met. FAULTED rollers: a ball may be
            // stuck in their grip - the wait is never met (no STACK EMPTY until they work again and a clean window ends).
            // Turning without judged readings (no paired speed: a slow hub) lets the window count - the blocker may close
            // at STACK EMPTY - but never clears "maybe loaded" (that needs the clean dwell)
            boolean rollerWaitDone = !in.hasRollers || ((emptyRollS >= cfg.gripToNipS || emptyRollRawS >= cfg.gripToNipS)
                    && !gripSuspected);
            if (!rollerWaitDone || Double.isNaN(emptyMax)) {
                emptyMax = in.idxTicks;
            } else if (in.idxTicks > emptyMax) {
                emptyTicks += in.idxTicks - emptyMax;
                emptyMax = in.idxTicks;
            }
        }
        if (feedOk) {
            pausedSince = Double.NaN;
            if (Double.isNaN(feedOkSince)) {
                feedOkSince = t;
            }
        } else {
            if (Double.isNaN(pausedSince)) {
                pausedSince = t;
            }
            feedOkSince = Double.NaN;
        }
        boolean feedOkSteady = feedOk && t - feedOkSince >= gateOkS;
        boolean settling = t - closedT < closeStillS;      // just BLOCKED: let the blocker get down first
        switch (gate) {
            case CLOSED:
                if (feedOkSteady && !settling) {
                    tries = 0;
                    if (lb) {
                        preBackOffSince = Double.NaN;       // LB reverses the stack: no opening of any kind now
                        break;
                    }
                    // the stack must be still - before a back-off AND before reusing a saved one (round 31): RB at load
                    // power may still push it; hold the load (holdForBackOff) and wait, at most preBackOffMaxS
                    boolean moving = !idxStill;              // round 32: commanded / seen moving within stillLagS
                    if (Double.isNaN(preBackOffSince)) {
                        preBackOffSince = t;
                    }
                    if (moving && t - preBackOffSince < preBackOffMaxS) {
                        break;
                    }
                    preBackOffSince = Double.NaN;
                    // rounds 30 / 31: the saved back-off counts only for a STILL stack that still HAS its clearance - RB
                    // (storage) may have pushed it forward since, or it is still moving (the wait timed out): then a
                    // fresh BACK_OFF from here (the reference is kept, so only the missing clearance is reversed)
                    if (backedOff && (moving || !(Double.isFinite(in.idxTicks) && Double.isFinite(backOffRef)
                            && in.idxTicks <= backOffRef - LR1Config.INDEXER_BACKOFF_TICKS + returnTolTicks))) {
                        backedOff = false;
                    }
                    if (backedOff) {
                        enter(Gate.OPENING, t);             // still backed off from the last try: no second back-off
                        break;
                    }
                    if (Double.isNaN(backOffRef)) {
                        backOffRef = in.idxTicks;           // an aborted try keeps its reference
                    }
                    reverseStartT = Double.NaN;
                    enter(Gate.BACK_OFF, t);
                    // round 35: the clearance already reported (a fallback from a saved back-off): no reverse power,
                    // only verify it with fresh readings
                    backOffVerifying = Double.isFinite(in.idxTicks) && Double.isFinite(backOffRef)
                            && backOffRef - in.idxTicks >= LR1Config.INDEXER_BACKOFF_TICKS;
                } else {
                    preBackOffSince = Double.NaN;
                }
                break;
            case BACK_OFF:
                // round 36: the reverse-motion timer runs only while reverse power is on (not in the verify state)
                // (round 37: real elapsed time, uncapped; round 38: only intervals with reverse power really APPLIED -
                // not while the indexer's MotorGuard is OFF / retrying)
                if (!Double.isNaN(reverseStartT) && !backOffVerifying && !(in.idxSent >= 0)) {
                    reverseActiveS += rawDt;
                }
                if (Double.isFinite(in.idxVel) && Double.isFinite(in.idxTicks)) {
                    if (in.idxVel > cfg.packStallTicksPerS) {
                        // still coasting forward (a late reading, a slow motor): the stack went further up
                        backOffRef = Double.isFinite(backOffRef) ? Math.max(backOffRef, in.idxTicks) : in.idxTicks;
                    } else if (in.idxVel < -cfg.packStallTicksPerS && Double.isNaN(reverseStartT)) {
                        reverseStartT = t;                  // the 0.5 s timeout counts from real reverse motion
                        reverseActiveS = 0;
                    }
                }
                // a cancel first (the blocker never left BLOCK: no fault), then the deadlines (an expired back-off
                // faults even if this late sample shows the travel), then the travel
                // (rounds 35 / 36: while only verifying - the reported clearance is there, fresh readings pending -
                // the reverse-motion timer is paused, and it continues from there when the reverse resumes; the
                // overall cap is never paused)
                boolean expired = (!backOffVerifying && !Double.isNaN(reverseStartT)
                        && reverseActiveS >= LR1Config.BLOCKER_BACKOFF_TIMEOUT_S) || t - gateT >= backOffCapS;
                boolean clearNow = Double.isFinite(in.idxTicks) && Double.isFinite(backOffRef)
                        && backOffRef - in.idxTicks >= LR1Config.INDEXER_BACKOFF_TICKS;
                if (!keepOpen) {
                    enter(Gate.CLOSED, t);
                } else if (expired) {
                    gateFault = "BACK-OFF: indexer did not move back - jammed / encoder?";
                    enter(Gate.FAULT, t);
                    o.rumbleMs = Math.max(o.rumbleMs, 800);
                } else if (clearNow && !(t - lastIdxFwdT >= stillLagS && idxFwdFreshN >= stillFreshReadings)) {
                    // round 35: the clearance is reported but not yet confirmed by fresh readings: STOP reversing (no
                    // over-travel on slow loops), the blocker stays closed; a shortfall resumes the reverse
                    backOffVerifying = true;
                } else if (!clearNow) {
                    backOffVerifying = false;               // short of the clearance: reverse (again)
                } else if (clearNow) {
                    // (round 32: and no forward motion seen within stillLagS - after a stillness-wait timeout the stack
                    // may still be advancing: keep reversing, the blocker stays closed)
                    backedOff = true;
                    // readiness again before RETRACT (review 1 #6) and no LB: else stay BLOCKED (backed off) and
                    // start over once LB is released
                    enter(feedOkSteady && !lb ? Gate.OPENING : Gate.CLOSED, t);   // the full gate, steady
                }
                break;
            case OPENING:
                if (hardClose || stopLatch) {
                    enter(Gate.CLOSING, t);
                } else if (t - gateT >= LR1Config.BLOCKER_DWELL_S) {
                    enter(Gate.OPEN, t);
                    forcedClose = null;
                    packed = false;                         // a stack packed in storage may move now
                    idxStallSince = Double.NaN;
                    kickRunS = 0;
                    resetEmpty();
                    resetStuck();
                    firstDipPending = ballAtTop;
                    o.rumbleMs = Math.max(o.rumbleMs, 100);   // "shoot now"
                }
                break;
            case OPEN:
                if (dip) {
                    firstDipPending = false;
                    resetEmpty();
                    tries = 0;
                }
                if (hardClose || stopLatch) {
                    enter(Gate.CLOSING, t);
                } else if (stuckFeedS >= stuckS) {
                    // the stack does not come back to the kicker: a jam - NOT an empty robot (stackMaybe stays)
                    gateFault = "FEED STUCK: the indexer could not bring the stack back to the kicker - jam? (Y clears)";
                    enter(Gate.FAULT_CLOSING, t);
                    o.rumbleMs = Math.max(o.rumbleMs, 800);
                } else if (firstDipPending && kickRunS >= firstDipS) {
                    tries++;
                    if (tries > 1) {
                        gateFault = "BLOCKER? no flywheel dip after " + tries + " tries - blocker / kicker?";
                        enter(Gate.FAULT_CLOSING, t);
                        o.rumbleMs = Math.max(o.rumbleMs, 800);
                    } else {
                        kickRunS = 0;
                        enter(Gate.OPENING, t);             // RETRACT again, dwell again
                    }
                } else if (emptyTicks >= emptyTravelTicks() && !rtIntake && !ltEject && !pullUnjudgedTail) {
                    // (round 29: not while the pull's tail is unresolved - an unjudged reading is pending; the tail is
                    // processed first, earlier in this loop)
                    emptyLatch = true;                      // the whole path moved with no ball: the stack is empty
                    if (volley) {
                        endVolley("STACK EMPTY");
                    }
                    rbNeedsRelease = in.rb;                 // RB held through it (PHYSICALLY - round 32: also under
                                                            // a START chord): no storage feed until a fresh press
                    // ... but "balls may be inside" is cleared only with a pit-CALIBRATED roller level (round 20: the
                    // only proof of "nothing in the rollers"); uncalibrated the robot stays "maybe loaded"
                    if (rollersCalibrated() && (!in.hasRollers || emptyRollS >= cfg.gripToNipS)) {
                        stackMaybe = false;
                        note(t, "STACK EMPTY: blocker closes (RB / X again to reopen)");
                    } else if (rollersCalibrated()) {
                        note(t, "STACK EMPTY - roller readings not judged (hub slow?): still 'maybe loaded'");
                    } else {
                        note(t, "STACK EMPTY - ROLLERS NOT CALIBRATED: still 'maybe loaded'");
                    }
                    ballAtTop = false;
                    enter(Gate.CLOSING, t);
                } else if (!feedOk && t - pausedSince >= pauseGraceS) {
                    enter(Gate.CLOSING, t);
                }
                break;
            case CLOSING:
            case FAULT_CLOSING:
                // round 34: and the indexer STILL by fresh readings (not a queued zero-speed one after a long loop);
                // a dead encoder cannot hold the blocker open: after closeMaxWaitS it closes anyway.
                // Review round 2: EVERY timeout close (closeMaxWaitS with no still readings, the closeCapS cap) goes
                // through the "GATE FORCED CLOSED" fault - only a close on proven stillness is a normal close
                boolean quiet = t - lastMoveT >= closeStillS && t - lastDipT >= closeStillS;
                if (quiet && idxStill) {
                    enter(gate == Gate.CLOSING ? Gate.CLOSED : Gate.FAULT, t);
                    closedT = t;
                } else if ((quiet && t - gateT >= closeMaxWaitS) || t - gateT >= closeCapS) {
                    // 11 Dec: the cap - the gate always LOCKs in the end (kicker + indexer have been 0 all along, so the
                    // motion read is coast / encoder noise); review round 1: a clear fault on the screen + in the log
                    String what = Double.isFinite(in.idxVel)
                            ? String.format(Locale.US, "while the indexer read %.0f t/s", in.idxVel)
                            : "with NO indexer speed reading";
                    forcedClose = String.format(Locale.US, "GATE FORCED CLOSED (%.1f s cap) %s%s - check E-IDX / a"
                            + " coasting stack", t - gateT, what, t - lastDipT < closeStillS ? " (flywheel dip recent)" : "");
                    note(t, forcedClose);
                    enter(gate == Gate.CLOSING ? Gate.CLOSED : Gate.FAULT, t);
                    closedT = t;
                }
                break;
            default:
                break;
        }
        if (volley && (gate == Gate.FAULT || gate == Gate.FAULT_CLOSING)) {
            endVolley("blocker fault");
            stopLatch = true;                               // Y clearing it never resumes the volley
        }

        o.blockerRetract = gate == Gate.OPENING || gate == Gate.OPEN || gate == Gate.CLOSING
                || gate == Gate.FAULT_CLOSING;
        o.kicker = gate == Gate.OPEN && feedOk ? LR1Config.KICKER_FEED_POWER : 0;

        // ---------- indexer (manual; the gate owns it while backing off / opening / paused / closing) ----------
        boolean idxOk = in.hasIndexer && in.indexerFault == null;
        settling = t - closedT < closeStillS;
        if (!rb && !volley) {
            packed = false;
        }
        if (!in.rb) {
            rbNeedsRelease = false;                         // round 31: only a PHYSICAL release (not a START chord mask)
        }
        double idx = 0;
        boolean rbFeed = false, holdForBackOff = false;
        // 6 Dec: storing is a no-turret job - an UNKNOWN turret angle (not configured / not zeroed / a fault that voids
        // the zero) does not stop RB; only a KNOWN angle outside the LOAD RANGE does
        boolean storeRangeOk = !turretAngleKnown(in) || cfg.inLoadRange(in.turretDeg);
        if (gate == Gate.BACK_OFF) {
            idx = backOffVerifying ? 0 : -LR1Config.INDEXER_BACKOFF_POWER;   // round 35: 0 while only verifying
        } else if (gate == Gate.OPEN) {
            if (volley && !lb && o.kicker != 0 && loadRange && !packedResting(t)) {
                idx = cfg.feedIndexerPower;                 // SHOOT ALL: feed only while the kicker takes the balls
                rbFeed = true;
            }
        } else if ((gate == Gate.CLOSED || gate == Gate.FAULT) && !settling) {
            if (rb && !lb) {
                holdForBackOff = gate == Gate.CLOSED && !Double.isNaN(preBackOffSince);
                // 8 Dec bug bash (BB01 F1): with aim on, RB held while its SHOOT ALL still WAITS for the gates (blocker
                // shut) STORES - collecting with aim on no longer piles balls up in the rollers; the stillness wait
                // before a back-off (holdForBackOff) stops it as before
                boolean volleyWaits = volley && gate == Gate.CLOSED;
                idx = storeRangeOk && !packedResting(t) && !holdForBackOff && (!rbNeedsRelease || volleyWaits)
                        ? cfg.indexerLoadPower : 0;
            } else if (lb && !rb) {
                idx = -cfg.indexerLoadPower;
            }
        }
        if (!idxOk || scoopBusy) {
            idx = 0;
            rbFeed = false;
        }
        // packed stack: the indexer stops itself before MotorGuard's stall rule (0.3 s) latches a JAM
        if (idx > 0) {
            if (Double.isNaN(idxRunSince)) {
                idxRunSince = t;
            }
            // 11 Dec: into the LOCKED gate (storing) a parked encoder's -20 / 0 / +20 must read as a stall (45 t/s: it
            // pushed the stack onto the lock); with the gate OPEN the stack only waits behind the kicker - there the
            // old 20 t/s stays, or every slow spin-up after a ball (< 45 for > 0.1 s) would rest the feed (sim: a slow
            // indexer fired 1 ball of 3)
            double packTps = gate == Gate.OPEN ? cfg.packStallTicksPerS : cfg.idxStillTicksPerS;
            boolean stalled = Double.isFinite(in.idxVel) && Math.abs(in.idxVel) < packTps;
            if (!stalled) {
                idxStallSince = Double.NaN;
                if (t - idxRunSince >= cfg.packMinRunS) {
                    packed = false;                         // it moves again
                }
            } else if (Double.isNaN(idxStallSince)) {
                idxStallSince = t;
            }
            if (t - idxRunSince >= cfg.packMinRunS && stalled && t - idxStallSince >= cfg.packStallS) {
                packed = true;
                packedT = t;
                if ((gate == Gate.CLOSED || gate == Gate.FAULT) && Double.isNaN(lbTop)) {
                    ballAtTop = true;                       // the stack stalled on the kicker / blocker
                    topTicks = in.idxTicks;
                }
                idx = 0;
                rbFeed = false;
            }
        }
        if (idx <= 0) {
            idxRunSince = Double.NaN;
            idxStallSince = Double.NaN;
        }
        if (idx < 0 && gate != Gate.BACK_OFF) {
            // LB reverse: the stack is somewhere lower now - a fresh back-off next time, no ball expected at the kicker
            // and no "empty" before the stack is back where it was (balls may still be inside: stackMaybe stays)
            if (Double.isFinite(in.idxTicks)) {
                // the highest place the stack was taken down from (a second LB from higher up refreshes it)
                lbTop = Double.isNaN(lbTop) ? in.idxTicks : Math.max(lbTop, in.idxTicks);
            }
            backOffRef = Double.NaN;
            backedOff = false;
            ballAtTop = false;
            resetStuck();
            resetEmpty();
        }
        o.indexer = idx;
        lastRbFeed = rbFeed;
        lastRbWant = gate == Gate.OPEN && volley && !lb && o.kicker != 0;

        // ---------- rollers (manual; off while the scoop swings; SHOOT ALL with the blocker open: gently IN) ----------
        // one gentle pull per STACK EMPTY window (just long enough for a gripped ball to reach the nip); after that no
        // new ball can come in without RT, so the distance that follows is about the balls already inside
        boolean feedRollers = gate == Gate.OPEN && volley && !lb && o.kicker != 0
                && ((emptyRollS < cfg.gripToNipS && emptyRollRawS < unjudgedPullMaxS) || gripSuspected);
        o.rollers = !rollersOk || (rt && lt) ? 0 : rt ? rollerInPower : lt ? cfg.ejectRollerPower
                : feedRollers ? cfg.feedRollerPower : 0;
        if (rtIntake || (o.indexer > 0 && gate != Gate.OPEN)) {
            stackMaybe = true;
        }
        if (gripSuspected && rollersPulled && o.rollers <= 0) {
            markGrip();                                     // they stop while a grip may be starting: count it
        }
        lastRollersIn = o.rollers > 0;
        lastRollerPower = o.rollers;


        // ---------- current reads (each is a hub command) ----------
        boolean slowZone = Double.isFinite(in.turretDeg) && TurretMath.inSlowZone(in.turretDeg);
        o.readTurretAmps = slowZone || o.turretPower != 0 || loop % Math.max(1, cfg.turretAmpsEvery) == 0;
        o.readIndexerAmps = o.indexer != 0;
        o.readRollerAmps = o.rollers != 0 || t <= rollerWatchUntil;   // grips are seen in the roller current

        lastKicker = o.kicker;
        lastIndexer = o.indexer;

        // ---------- "Last button": what the press did, or exactly why it could not (refreshed while it matters) ----
        String why = shootWhy(in, healthy, inRange, loadRange, readyNow, shotGeomOk, tooClose);
        if ("X".equals(btnKey) && aimMode) {
            List<String> p = aimProblems(in, healthy);
            btnText = "AIM ON" + (!p.isEmpty() ? " - can't aim: " + String.join(", ", p)
                    : (aimed ? ": AIMED" : inRange ? ": aiming" : ": CELL out of turret range - turn the robot")
                    + String.format(Locale.US, ", flywheel %.0f / %.0f RPM%s", in.shooterRpm, shooterRpmCmd,
                    readyNow ? " READY" : ""));
        }
        // a held button rewrites the line only from its own press on (a later press of another button stays shown)
        String trig = rt ? "RT" : "LT";
        if ((rt || lt) && (trig.equals(btnKey) || (rt ? !(last.rt > 0.5) : !(last.lt > 0.5)))) {
            button(trig, !in.hasRollers ? "can't: rollers not configured" : in.rollerFault != null
                    ? "can't: rollers JAM - release, tap Y or B" : scoopBusy ? "waits: scoop moving"
                    : rt && lt ? "RT + LT: nothing" : rt ? "intake IN" : "intake OUT");
        }
        if (lb && !rb && ("LB".equals(btnKey) || !last.lb)) {
            button("LB", !in.hasIndexer ? "can't: indexer not configured" : in.indexerFault != null
                    ? "can't: indexer JAM - release LB, tap Y or B" : scoopBusy ? "waits: scoop moving"
                    : o.indexer < 0 ? "indexer OUT" : gate != Gate.CLOSED && gate != Gate.FAULT
                    ? "waits: blocker open / closing" : "waits: blocker just closed");
        }
        if ((rb && !last.rb) || ("RB".equals(btnKey) && (rb || volley || volleyEndPending))) {
            button("RB", rbText(in, scoopBusy, storeRangeOk, holdForBackOff, settling, why));
            volleyEndPending = false;
        }
        warnings(in, o, healthy, t, rb, rt, loadRange, turretOk, tooClose);
        last = copyButtons(in);
        return o;
    }

    /** STACK EMPTY distance: the whole nip -> kicker path plus one ball pitch, in indexer encoder ticks */
    public double emptyTravelTicks() {
        return (cfg.nipToKickerPitches + 1) * cfg.ballPitchMm * cfg.indexerTicksPerMm;
    }

    /** SHOOT ALL ends (the gate closes on its own rules: STACK EMPTY / stop latch / aim off / fault) */
    private void endVolley(String why) {
        volley = false;
        volleyEnd = why;
        volleyEndPending = true;
        rbStart = false;
    }

    /** the PLAY BLOCK write (review): no indexer for closeStillS from it, as after any close */
    @Override
    public void blockerClosedAt(double t) {
        closedT = Math.max(closedT, t);
    }

    /** STACK EMPTY travel (every dip, RT, LB, entering OPEN) */
    private void resetEmpty() {
        windowReadT0 = lastDwellReadT;                      // round 31: credit only intervals that start after this
        emptyTicks = 0;
        emptyMax = Double.NaN;
        emptyRollS = 0;
        emptyRollRawS = 0;
    }

    /** every FEED STUCK timer (Y, entering OPEN, LB reverse) */
    private void resetStuck() {
        stuckRef = Double.NaN;
        stuckFeedS = 0;
    }

    private void rollerGrip() {
        markGrip();
        grips++;
        pullGripped = true;
    }

    /**
     * current over the calibrated level beyond the calibrated spin-up current. The deficit below the free speed counts
     * as spin-up only up to what the calibrated spin-up curve expects at this age (segD0 x exp(-age / tau) + margin);
     * NaN = unknown (a spin-up with no calibrated spin-up current is no evidence either way)
     */
    private double spinExcess(RollerLevel lv, double amps, double vel, double age, boolean stamped) {
        double deficit = lv.vel > 0 ? Math.max(0, 1 - vel / lv.vel) : 0;
        if (deficit <= spinDeficitFrac) {
            return amps - lv.amps;
        }
        if (!Double.isFinite(lv.spinK)) {
            return Double.NaN;
        }
        double d = deficit;
        // (from a REVERSE start - eject then intake - the plugging current tapers the guard and the calibrated curve
        // does not hold: the measured deficit then; RT means "maybe loaded" anyway)
        if (Double.isFinite(lv.tauS) && lv.tauS > 0 && segStartVel >= 0) {
            double d0 = lv.vel > 0 ? Math.min(1, Math.max(0, 1 - segStartVel / lv.vel)) : 1;
            // time since it started turning: the age (from the read stamps, else one loop generous) - the dead time
            double turning = age - capAge0 - (stamped ? 0 : lastLoopDt) - (capAge0 > 0 ? 0 : lv.deadS);
            d = Math.min(d, d0 * Math.exp(-Math.max(0, turning) / lv.tauS) + spinCapMargin);
        }
        return amps - lv.amps - lv.spinK * d;
    }

    private void newRollerSegment(int key, double t0, double startVel) {
        segT0 = t0;
        segStartVel = Double.isFinite(startVel) ? startVel : 0;     // signed (< 0 = turning out at the start)
        segKey = key;
        segAllN = 0;
        segAllAmps = 0;
        segFwdN = 0;
        capAge0 = 0;
        segStampT0 = Double.NaN;
        segSettled = false;
        segVels.clear();
        segSettledReadings.clear();
        pendingInSettled = false;
    }

    /** the last powered reading after a stop {amps, |vel|, key, age}: against this pull's settled readings + the level */
    private void judgeStop(double[] s, double thr) {
        double amps = s[0], vel = s[1], age = s[3];
        boolean stamped = s[4] != 0;
        int key = (int) s[2];
        RollerLevel lv = rollerLevels.get(key);
        java.util.ArrayDeque<double[]> ref = new java.util.ArrayDeque<>(segSettledReadings);
        if (pendingInSettled && !ref.isEmpty()) {
            ref.removeLast();                               // not against itself
        }
        boolean grip = false;
        boolean ownRef = segKey == key && ref.size() >= 3;
        if (ownRef) {
            double[] m = meanOf(ref, ref.size());
            double[] sd = sdOf(ref, m);
            // half a threshold / stopDipFrac, or 3 sigma of this pull's own reading noise if that is more
            double ampsLimit = Math.max(0.5 * thr, 3 * sd[0]);
            double dipLimit = Math.max(stopDipFrac, m[1] > 0 ? 3 * sd[1] / m[1] : 0);
            grip = amps - m[0] > ampsLimit || vel < (1 - dipLimit) * m[1];
        }
        if (lv != null) {
            // the calibrated level + spin-up (capped by the calibrated curve); + a quarter of the allowance right after
            // power-on (a very short tap: conservative, the stop reading is the last chance to see it)
            double limit = age <= lv.deadS + startupAllowanceS + 1e-9 ? thr + 0.25 * startupAllowanceA : thr;
            grip |= spinExcess(lv, amps, vel, age, stamped) > limit;
        } else if (!ownRef && segKey == key && segAllN >= 2 && amps - segAllAmps / segAllN > thr) {
            grip = true;
        }
        if (grip) {
            markGrip();                                     // maybe loaded (the settled readings before were clean)
            grips++;
        }
    }

    /** standard deviation {amps, vel} of the readings around their mean m */
    private static double[] sdOf(java.util.ArrayDeque<double[]> q, double[] m) {
        double a = 0, v = 0;
        for (double[] r : q) {
            a += (r[0] - m[0]) * (r[0] - m[0]);
            v += (r[1] - m[1]) * (r[1] - m[1]);
        }
        int n = Math.max(1, q.size() - 1);
        return new double[]{Math.sqrt(a / n), Math.sqrt(v / n)};
    }

    /** mean {amps, vel} of the newest n readings */
    private static double[] meanOf(java.util.ArrayDeque<double[]> q, int n) {
        double a = 0, v = 0;
        int k = 0;
        java.util.Iterator<double[]> it = q.descendingIterator();
        while (it.hasNext() && k < n) {
            double[] r = it.next();
            a += r[0];
            v += r[1];
            k++;
        }
        return k == 0 ? new double[]{Double.NaN, Double.NaN} : new double[]{a / k, v / k};
    }

    /**
     * A pull ended. Round 20: only the pit calibration may be a reference ("no ball in the rollers" cannot be proven by
     * watching them run); a CLEAN pull (no grip, settled, >= learnMinSettled settled readings, no step going on) that
     * agrees with the current level only REFINES it, and only within calDriftA / calDriftSpeedFrac of the calibration
     * (temperature / wear drift) - a drag can never become the reference.
     */
    private void learnFromPull() {
        RollerLevel lv = rollerLevels.get(segKey);
        if (lv == null || pullGripped || !segSettled || segSettledReadings.size() < learnMinSettled) {
            return;
        }
        if (Double.isFinite(gripDetector.step()) && Math.abs(gripDetector.step()) >= 0.5 * gripDetector.thresholdA) {
            return;
        }
        double[] m = meanOf(segSettledReadings, segSettledReadings.size());
        boolean agrees = Math.abs(m[0] - lv.amps) <= learnMarginA && Math.abs(m[1] - lv.vel) <= rollerAgreeSpeedFrac * lv.vel;
        if (!agrees) {
            return;
        }
        lv.amps = clamp(lv.amps + 0.2 * (m[0] - lv.amps), lv.calAmps - calDriftA, lv.calAmps + calDriftA);
        lv.vel = clamp(lv.vel + 0.2 * (m[1] - lv.vel), lv.calVel * (1 - calDriftSpeedFrac),
                lv.calVel * (1 + calDriftSpeedFrac));
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    /**
     * Round 20: the KNOWN-CLEAR pit calibration ("LR1 Roller Calibrate (rollers EMPTY)", validated by the caller) -
     * the only reference that lets STACK EMPTY clear "balls may be inside". null = not calibrated.
     */
    public void setRollerCalibration(org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration cal) {
        rollerLevels.clear();
        if (cal == null) {
            return;
        }
        for (org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration.Entry e : cal.entries()) {
            RollerLevel lv = new RollerLevel();
            lv.amps = lv.calAmps = e.amps;
            lv.vel = lv.calVel = e.vel;
            lv.spinK = e.spinK;
            lv.tauS = e.tauS;
            lv.deadS = e.deadS;
            rollerLevels.put(powerKey(e.power), lv);
        }
    }

    /** null = usable for this config; else why not (the bench anchors, both powers present, the taper margin) */
    public static String validateCalibration(org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration cal,
                                             TeleOpConfig cfg) {
        return org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration.validate(cal, cfg.feedRollerPower,
                DEFAULT_ROLLER_IN_POWER, cfg.rollerFreeAmpsMax, cfg.rollerFreeSpeedMinFrac,
                LR1Config.freeTicksPerS(LR1Config.ROLLERS), new org.firstinspires.ftc.teamcode.lr1.logic.MotorGuard().taperA,
                cfg.rollerTaperMarginA);
    }

    /** a ball is (or may be) in the rollers' grip: maybe loaded, and a new STACK EMPTY window */
    private void markGrip() {
        stackMaybe = true;
        resetEmpty();
    }

    private static int powerKey(double power) {
        return (int) Math.round(power * 20);
    }

    private boolean packedResting(double t) {
        return packed && t - packedT < cfg.packRestS;      // packed: rest, then try again (a ball may wait at the nip)
    }

    /** Y / B: clear the faults; returns what happened (for the "Last button" line) */
    private String clearFaults(TeleOpLogic.Inputs in, TeleOpLogic.Outputs o, double t, boolean feedHeld,
                               boolean allowTurret) {
        boolean anyFault = in.shooterFault != null || in.indexerFault != null || in.rollerFault != null
                || in.turretFaultKind != TurretGuard.Fault.NONE || gate == Gate.FAULT || gate == Gate.FAULT_CLOSING
                || !gateFault.isEmpty();
        // 8 Dec bug bash (BB01 F8): never a refusal text when there is no fault to clear
        if (gate != Gate.CLOSED && gate != Gate.FAULT) {
            return anyFault ? "faults not cleared: blocker still open / closing - press again" : "no faults";
        }
        if (feedHeld) {
            return anyFault ? "faults not cleared: release RT / LT / RB / LB first" : "no faults";   // a stall would
        }                                                                           // be re-commanded at once
        // Y's shooter re-arm is timed by the ShooterGuard alone (5 s after the trip, 3 per run) - never by the general
        // 2 s throttle below, and it never starts that throttle (review round 3)
        String shooterRes = ManualLogic.shooterRearmText(in, allowTurret, aimMode, "X = AIM ON spins it");
        if (allowTurret && in.shooterFault != null && in.shooterRearmNo == null) {
            o.rearmShooter = true;
        }
        // the 2 s throttle guards only REAL non-shooter clears and only such a clear starts it (review round 4: a Y
        // whose only effect was a refused shooter re-arm must not block the next fault's clear)
        // (a turret fault counts only when THIS request may clear it: Y, within the TurretFaultClear rules - round 5)
        boolean turretClearable = allowTurret && in.turretFaultKind != TurretGuard.Fault.NONE
                && turretClear.refusal(in.turretFaultKind, in.turretZeroTrusted) == null;
        boolean other = in.indexerFault != null || in.rollerFault != null || gate == Gate.FAULT || !gateFault.isEmpty()
                || turretClearable;
        if (other && t - lastClearT < cfg.clearFaultsEveryS) {
            return in.shooterFault != null ? "other faults cleared < 2 s ago" + shooterRes : "faults cleared < 2 s ago";
        }
        if (other) {
            lastClearT = t;
        }
        o.clearFaults = true;                                // the OpMode resets indexer / roller guards
        if (gate == Gate.FAULT) {
            gate = Gate.CLOSED;
        }
        gateFault = "";
        packed = false;
        resetStuck();
        String res = "faults cleared" + shooterRes;
        if (in.turretFaultKind != TurretGuard.Fault.NONE && !allowTurret) {
            res += " (turret fault: tap Y)";               // B never re-powers the turret (TurretFaultClear budget)
        } else if (in.turretFaultKind != TurretGuard.Fault.NONE) {
            String no = turretClear.refusal(in.turretFaultKind, in.turretZeroTrusted);
            if (no == null) {
                turretClear.use();
                o.clearTurretFault = true;
                res += ", TURRET CURRENT cleared (" + turretClear.remaining() + " clears left)";
            } else {
                res += ", turret NOT: " + no;
                o.rumbleMs = Math.max(o.rumbleMs, 300);
            }
        }
        note(t, res);
        return res;
    }

    private String rbText(TeleOpLogic.Inputs in, boolean scoopBusy, boolean storeRangeOk, boolean holdForBackOff,
                          boolean settling, String shootWhy) {
        if (!in.hasIndexer) {
            return "can't: indexer not configured";
        }
        if (in.indexerFault != null) {
            return "can't: indexer JAM - release RB, tap Y or B";
        }
        if (scoopBusy) {
            return "waits: scoop moving";
        }
        if (in.lb) {
            return "RB + LB: nothing";
        }
        if (volley) {
            String v;
            switch (gate) {
                case OPEN:
                    v = out.indexer > 0 ? "SHOOT ALL: feeding the kicker"
                            : "SHOOT ALL paused: " + (shootWhy == null ? "waiting for the next ball" : shootWhy);
                    break;
                case BACK_OFF:
                case OPENING:
                    v = "SHOOT ALL: blocker opening";
                    break;
                case CLOSING:
                    v = "SHOOT ALL paused: blocker closing" + (shootWhy == null ? "" : " - " + shootWhy);
                    break;
                default:
                    v = "SHOOT ALL waits: " + (shootWhy == null ? "blocker about to open" : shootWhy);
                    break;
            }
            return v + " | RB again / B = stop";
        }
        if (volleyEnd != null) {
            return "SHOOT ALL ended: " + volleyEnd + (gate == Gate.CLOSED || gate == Gate.FAULT ? ""
                    : " - blocker closes") + (rbNeedsRelease && in.rb ? " (release RB)" : "");
        }
        switch (gate) {
            case OPEN:
                return "blocker open - indexer holds (RB with the flywheel on = SHOOT ALL)";
            case BACK_OFF:
            case OPENING:
                return "blocker opening - tap RB = SHOOT ALL";
            case CLOSING:
            case FAULT_CLOSING:
                return "waits: blocker closing";
            default:
                break;
        }
        String shoot = !aimMode ? " (X = AIM ON, then tap RB = SHOOT ALL)"
                : shootWhy != null ? " - can't shoot: " + shootWhy : "";
        if (out.indexer > 0) {
            return "indexer IN (store)" + shoot;
        }
        String w = settling ? "blocker just closed" : rbNeedsRelease ? "release RB, press again"
                : packed ? "stack packed (full) - rests, retries" : !storeRangeOk ? "turret outside " + cfg.loadRangeText() + " - turn the robot"
                : holdForBackOff ? "blocker about to open" : "waits";
        return "indexer holds: " + w + shoot;
    }

    /** the "Last button" line: "X -> AIM ON - can't aim: turret not zeroed" */
    private void button(String key, String text) {
        btnKey = key;
        btnText = text;
    }

    /** what the driver last pressed and what it did / why it could not (always on the screen) */
    public String lastButton() {
        return btnKey == null ? "none yet" : btnKey + " -> " + btnText;
    }

    /**
     * the turret angle is trustworthy (for the LOAD RANGE) - separate from "may aim": a CURRENT fault stops the turret
     * but keeps a trusted zero; JUMP / LIMIT / ENCODER (zero not trusted) and no zero = unknown
     */
    static boolean turretAngleKnown(TeleOpLogic.Inputs in) {
        return in.turretZeroed && Double.isFinite(in.turretDeg) && (in.turretFault == null
                || (in.turretFaultKind == TurretGuard.Fault.CURRENT && in.turretZeroTrusted));
    }

    private static String turretWhy(TeleOpLogic.Inputs in) {
        return !in.hasTurret ? "turret not configured" : !in.turretZeroed ? "turret not zeroed"
                : in.turretFaultKind == TurretGuard.Fault.ENCODER ? "turret encoder not counting - not connected?"
                : "turret fault";
    }

    /** everything missing for aim mode (empty = it can aim) */
    private List<String> aimProblems(TeleOpLogic.Inputs in, boolean healthy) {
        List<String> r = new ArrayList<>();
        if (!in.hasTurret) {
            r.add("turret not configured");
        } else if (!in.turretZeroed) {
            r.add("turret not zeroed (INIT: on the mark, HOLD X)");
        } else if (in.turretFault != null) {
            r.add(in.turretFaultKind == TurretGuard.Fault.ENCODER
                    ? "turret encoder not counting - turret not connected?" : "turret fault (Y clears)");
        }
        if (!in.hasShooter) {
            r.add("shooter not configured");
        } else if (in.shooterFault != null) {
            r.add(ManualLogic.shooterFaultText(in));
        } else if (flywheelDead) {
            r.add("flywheel not turning - shooter not connected?");
        }
        if (!in.hasKicker) {
            r.add("kicker not configured");
        }
        if (!in.hasBlocker) {
            r.add("blocker not configured");
        }
        if (!in.hasIndexer) {
            r.add("indexer not configured");
        } else if (in.indexerFault != null) {
            r.add("indexer JAM (Y / B clears)");
        }
        if (!healthy) {
            r.add("no pose (HOLD B 1.5 s on the start mark)");
        }
        return r;
    }

    /** why the blocker does not open for a shot now (null = nothing in the way) */
    private String shootWhy(TeleOpLogic.Inputs in, boolean healthy, boolean inRange, boolean loadRange,
                            boolean readyNow, boolean shotGeomOk, boolean tooClose) {
        if (!aimMode) {
            return "aim is off - X = AIM ON";
        }
        List<String> r = aimProblems(in, healthy);
        if (!r.isEmpty()) {
            return String.join(", ", r);
        }
        if (!gateFault.isEmpty()) {
            return "blocker fault (Y / B clears)";
        }
        if (scoop.moving()) {
            return "scoop moving";
        }
        if (!inRange) {
            return "CELL out of turret range - turn the robot";
        }
        if (!loadRange) {
            return "turret outside " + cfg.loadRangeText() + " - turn the robot";
        }
        if (emptyLatch) {
            return "STACK EMPTY (RB / X again)";
        }
        if (stopLatch) {
            return "SHOOT ALL stopped (RB / X again)";
        }
        if (!aimed) {
            return "not aimed yet";
        }
        if (!readyNow) {
            return String.format(Locale.US, "flywheel not ready (%.0f / %.0f RPM)", in.shooterRpm, shooterRpmCmd);
        }
        if (!shotGeomOk) {
            return !solver.speedOk ? "driving too fast" : !solver.yawOk ? "turning too fast"
                    : !solver.offAxisOk ? "too far off the CELL axis" : tooClose ? "too close to the CELL" : "shot gates";
        }
        return null;
    }

    private void warnings(TeleOpLogic.Inputs in, TeleOpLogic.Outputs o, boolean healthy, double t, boolean rb,
                          boolean rt, boolean loadRange, boolean turretOk, boolean tooClose) {
        List<String> w = o.warnings;
        if (!healthy) {
            w.add("POSE UNHEALTHY / NOT SET: robot-centric, no aim (HOLD B 1.5 s on the start mark)");
        }
        if (in.hasTurret && !in.turretZeroed) {
            w.add("TURRET NOT ZEROED: it does not move, no aim (INIT: turret on the mark, HOLD X)");
        }
        if (aimMode) {
            if (healthy && !solver.turretInRange) {
                w.add(String.format(Locale.US, "OUT OF TURRET RANGE: wants %.0f deg (" + TurretMath.rangeText() + ") - turn the robot",
                        solver.turretWantedDeg));
            } else if (healthy && turretOk && !loadRange) {
                w.add(String.format(Locale.US, "TURRET %.0f deg outside " + cfg.loadRangeText() + ": blocker shut - turn the robot",
                        in.turretDeg));
            }
            if (healthy) {
                if (!solver.speedOk) {
                    w.add(String.format(Locale.US, "TOO FAST %.0f in/s (max %.0f): no feed", solver.speedInPerS,
                            cfg.maxShotSpeedInPerS));
                }
                if (!solver.yawOk) {
                    w.add(String.format(Locale.US, "TURNING %.0f deg/s (max %.0f): no feed", solver.yawRateDegS,
                            cfg.maxShotYawRateDegS));
                }
                if (!solver.offAxisOk) {
                    w.add(String.format(Locale.US, "%.0f deg off the CELL axis (max %.0f): no feed",
                            solver.offAxisDeg, solver.offAxisMaxDeg));
                }
                if (tooClose) {
                    w.add(String.format(Locale.US, "TOO CLOSE %.0f in (min %.0f): no feed", solver.distanceIn,
                            table.minDistance()));
                } else if (solver.distanceIn > table.maxDistance()) {
                    w.add(String.format(Locale.US, "DISTANCE %.0f in beyond the table (%.0f): RPM clamped",
                            solver.distanceIn, table.maxDistance()));
                }
            }
            if (interlock != null) {
                w.add(interlock);
            }
            if (emptyLatch) {
                w.add("STACK EMPTY: RB / X again to reopen");
            } else if (stopLatch) {
                w.add("SHOOT ALL stopped: blocker shut - RB / X again to reopen");
            }
        }
        if (in.turretFault != null) {
            String no = turretClear.refusal(in.turretFaultKind, in.turretZeroTrusted);
            w.add(in.turretFault + (no == null ? " (Y clears, " + turretClear.remaining() + " left)" : " - " + no));
        }
        if (in.shooterFault != null) {
            w.add(in.shooterFault + " (Y clears)");
        }
        if (in.indexerFault != null) {
            w.add(in.indexerFault + " (release RB / LB, Y clears)");
        }
        if (in.rollerFault != null) {
            w.add(in.rollerFault + " (release RT / LT, Y clears)");
        }
        if (!gateFault.isEmpty()) {
            w.add("BLOCKER: " + gateFault + " (Y clears)");
        }
        if (rb && turretAngleKnown(in) && !cfg.inLoadRange(in.turretDeg) && in.indexerFault == null) {
            w.add("RB: turret outside the LOAD RANGE (" + cfg.loadRangeText() + ") - indexer holds");
        }
        if (rb && packed) {
            w.add("RB: stack packed - indexer rests, retries");
        }
        if (rt && !in.hasRollers) {
            w.add("RT: rollers not configured");
        }
        if (!scoop.refused().isEmpty()) {
            w.add(scoop.refused());
        }
        if (forceRobotCentric) {
            w.add("ROBOT-CENTRIC (BACK)");
        }
        if (!rollersCalibrated() && in.hasRollers) {
            w.add("ROLLERS NOT CALIBRATED - run LR1 Roller Calibrate");
        }
        boolean noteShown = note != null && t - noteT < 2.0;
        if (noteShown) {
            w.add(note);
        }
        if (forcedClose != null && !(noteShown && forcedClose.equals(note))) {
            w.add(forcedClose);                             // review round 1: stays until the gate opens again
        }
    }

    private void switchCell(TeleOpLogic.Outputs o, double t) {
        setCell(cell == FieldConstants.Cell.AUDIENCE ? FieldConstants.Cell.REAR : FieldConstants.Cell.AUDIENCE);
        o.rumbleMs = Math.max(o.rumbleMs, 300);
        note(t, "TARGET: " + cell + " CELL");
    }

    private void note(double t, String s) {
        note = s;
        noteT = t;
    }

    private void enter(Gate g, double t) {
        gate = g;
        gateT = t;
        backOffVerifying = false;
    }

    @Override
    public List<String> describe(TeleOpLogic.Inputs in) {
        List<String> l = new ArrayList<>();
        l.add("Last button: " + lastButton());
        l.add("TARGET: " + cell + " CELL   (tap START = switch)");
        l.add(String.format(Locale.US, "AIM %s  blocker %s  %s  %s", aimMode ? "ON (B = off)" : "off (X = on)", gate,
                aimed ? "AIMED" : "not aimed", volley ? "SHOOT ALL (RB = stop)" : "RB tap = SHOOT ALL"));
        l.add(String.format(Locale.US, "Pose %.1f, %.1f in  %.0f deg  %s", in.poseX, in.poseY,
                Math.toDegrees(in.heading), in.poseHealthy ? "OK" : "UNHEALTHY"));
        l.add(String.format(Locale.US, "dist %.0f in  turret %.0f -> %.0f deg  shots %d", solver.realDistanceIn,
                in.turretDeg, turretTargetDeg, shots));
        l.add(String.format(Locale.US, "Flywheel %.0f / %.0f RPM  %s", in.shooterRpm, shooterRpmCmd,
                in.shooterReady ? "READY" : "-"));
        l.add("Drive " + (out.fieldCentric ? "FIELD" : "ROBOT") + (slow ? " SLOW" : "") + "   scoop " + scoop.state()
                + (stackMaybe ? " (balls maybe in)" : "") + (driveOffsetRad != 0 ? String.format(Locale.US,
                "   fwd offset %.0f deg", Math.toDegrees(driveOffsetRad)) : ""));
        return l;
    }

    private static boolean pressed(boolean now, boolean before) {
        return now && !before;
    }

    private static TeleOpLogic.Inputs copyButtons(TeleOpLogic.Inputs in) {
        TeleOpLogic.Inputs c = new TeleOpLogic.Inputs();
        c.a = in.a;
        c.b = in.b;
        c.x = in.x;
        c.y = in.y;
        c.lb = in.lb;
        c.rb = in.rb;
        c.up = in.up;
        c.down = in.down;
        c.left = in.left;
        c.right = in.right;
        c.back = in.back;
        c.start = in.start;
        c.l3 = in.l3;
        c.r3 = in.r3;
        c.lt = in.lt;
        c.rt = in.rt;
        return c;
    }

    // ---- read-outs for telemetry / tests ----
    public boolean aimMode() {
        return aimMode;
    }

    public boolean slow() {
        return slow;
    }

    public boolean robotCentricForced() {
        return forceRobotCentric;
    }

    public Gate gate() {
        return gate;
    }

    /** SHOOT ALL (RB tap) is running */
    public boolean volley() {
        return volley;
    }

    /** why the last SHOOT ALL ended (null = none since the last RB press) */
    public String volleyEnd() {
        return volleyEnd;
    }

    public double driveOffsetRad() {
        return driveOffsetRad;
    }

    public FieldConstants.Cell cell() {
        return cell;
    }

    /** a ball is believed to be at the kicker (the stack stalled there): its first dip is demanded */
    public boolean ballAtTop() {
        return ballAtTop;
    }

    /** the roller level for a power (NaN = none) and whether there is a calibrated one */
    public double rollerLevelAmps(double power) {
        RollerLevel lv = rollerLevels.get(powerKey(power));
        return lv == null ? Double.NaN : lv.amps;
    }

    public boolean rollerLevelConfirmed(double power) {
        RollerLevel lv = rollerLevels.get(powerKey(power));
        return lv != null;
    }

    /** the gentle-pull power is pit-calibrated (or there are no rollers): STACK EMPTY may clear "maybe loaded" */
    /** the learned spin-up current per unit speed deficit at that power (NaN = none) */
    public double rollerSpinK(double power) {
        RollerLevel lv = rollerLevels.get(powerKey(power));
        return lv == null ? Double.NaN : lv.spinK;
    }

    /** the gentle pull's rolling time in this STACK EMPTY window (turning IN only) */
    public double rollerDwellS() {
        return emptyRollS;
    }

    public boolean rollersCalibrated() {
        return !lastHasRollers || rollerLevelConfirmed(cfg.feedRollerPower);
    }

    /** the back-off reference (ticks; NaN = none) */
    public double backOffRefTicks() {
        return backOffRef;
    }

    /** roller grips seen so far (current step + speed dip) */
    public int gripEdges() {
        return grips;
    }

    /** STACK EMPTY window: forward travel credited so far (ticks) and the highest position it counts from */
    public double emptyCreditTicks() {
        return emptyTicks;
    }

    public double emptyMaxTicks() {
        return emptyMax;
    }

    /** balls may be in the robot (scoop DEPLOY refused) */
    public boolean stackMaybeLoaded() {
        return stackMaybe;
    }

    /** flywheel dips (balls out) counted while the blocker was open */
    public int shots() {
        return shots;
    }

    public String gateFault() {
        return gateFault;
    }

    /** the target CELL (HOLD Y switches it) */
    public void setCell(FieldConstants.Cell c) {
        cell = c;
        aimGate.reset();
    }

    public String interlock() {
        return interlock;
    }

    @Override
    public boolean aimed() {
        return aimed;
    }

    @Override
    public double turretTargetDeg() {
        return turretTargetDeg;
    }

    @Override
    public ShotSolver solver() {
        return solver;
    }

    @Override
    public void turretClearFailed() {
        turretClear.refund();
        note = "Y: TURRET clear failed - pit only (re-zero in INIT)";
    }

    @Override
    public Object[] logTail() {
        return new Object[]{gate, stackMaybe ? 1 : 0, (aimMode ? "aim " : "- ") + cell, shots, lastDipT == lastT ? 1 : 0,
                dips.baselineValid() ? 1 : 0, (interlock == null ? (gateFault.isEmpty() ? "" : gateFault) : interlock)
                + (forcedClose == null ? "" : " | " + forcedClose)};
    }

    @Override
    public boolean busy() {
        return gate != Gate.CLOSED && gate != Gate.FAULT;
    }

    /** gamepad layout for the INIT screen (short lines: the driver reads them) */
    public static String[] gamepadDiagram() {
        return new String[]{
                "LT intake OUT       RT intake IN",
                "LB indexer OUT      RB hold = indexer IN (store)",
                "RB TAP (flywheel on) = SHOOT ALL until empty; RB again / B = stop",
                "Kicker runs by itself while the blocker is open and every gate passes",
                "L stick drive (HOLD L3 = slow)   R stick turn",
                "D-pad 85 % + R stick turn, release = 0.3 s ramp to stop",
                "X AIM ON (flywheel + turret)",
                "B AIM OFF + flywheel off + turret home + clear faults",
                "HOLD B 1.5 s (robot still on the start mark): POSE RESET",
                "A scoop OUT / IN      Y clear faults",
                "START tap: switch target CELL AUDIENCE / REAR",
                "BACK: FIELD-centric (stick up = away from you) <-> ROBOT-centric (stick up = robot front)",
                "R3: forward reset - stick up = where the robot points NOW"
        };
    }
}
