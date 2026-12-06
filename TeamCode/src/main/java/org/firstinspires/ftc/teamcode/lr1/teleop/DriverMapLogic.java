package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.AimGate;
import org.firstinspires.ftc.teamcode.lr1.logic.DipDetector;
import org.firstinspires.ftc.teamcode.lr1.logic.HoldToConfirm;
import org.firstinspires.ftc.teamcode.lr1.logic.MecanumMix;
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
 * Gamepad 1 (one driver)        does
 * left stick / right stick X    drive + slide FIELD-centric (robot-centric while the pose is unhealthy) / turn
 * RT / LT (hold)                rollers IN / OUT
 * RB / LB (hold)                indexer IN (storage behind the closed blocker, or feed when it is open) / REVERSE
 * D-pad (hold)                  FULL speed, field-centric (up = away from the driver); sticks ignored; release = stop
 *                               (the sticks must go back to neutral before they drive again)
 * A / HOLD A 1 s                scoop deploy / stow (also while driving) / deploy even if balls may be inside
 * X                             AIM MODE ON: flywheel to the table RPM, turret tracks the CELL; the blocker opens by
 *                               itself when aimed + flywheel ready + every shot gate (kicker runs, RB shoots)
 * B                             AIM MODE OFF: blocker closes (feed still first; flywheel kept until BLOCKED, then
 *                               off), turret HOME (180)
 * L3 / R3                       slow drive on / off  /  driver "forward" = where the robot front points now
 * START (hold 1.5 s, still)     RESET POSE: the robot is on the start mark
 * BACK                          field-centric / robot-centric
 * Y tap / HOLD Y 1 s            clear faults / target CELL AUDIENCE <-> REAR (one gesture, fresh press only)
 * </pre>
 *
 * <b>Blocker ("gate")</b> - the BlockerSequence rules with manual feeding:
 * <ul>
 *   <li>opens (BACK_OFF -> OPENING -> OPEN) only in aim mode with no interlock, the turret aimed (AimGate), the CELL
 *       inside the turret range, the turret inside the LOAD RANGE (90..270, RB can feed), the flywheel ready for the
 *       current target with THIS loop's reading in band and a settled dip baseline, and every shot gate (speed, yaw
 *       rate, off-axis, distance >= the table's first row; beyond the last row = warning only, clamped RPM) - all of it
 *       for {@link #gateOkS} in a row, and not within {@link #closeStillS} after a BLOCK. Back-off first (ball 1 off
 *       the pin, 0.5 s timeout = FAULT; done once: while the stack is still backed off the next try skips it);
 *       readiness is checked again before RETRACT; the kicker waits for the blocker dwell;</li>
 *   <li>OPEN: the kicker runs (and RB feeds) only while all of that holds; a loss pauses the kicker and the indexer in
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
 * The indexer pushes IN only with the turret zeroed and inside the LOAD RANGE and stops itself when the stack is packed
 * (before MotorGuard's 0.3 s stall rule; rests, then retries). On the scoop's command loop and while it swings the
 * indexer and the rollers are off; DEPLOY (judged on the state of THIS loop) is refused while RB / LB / RT is held or
 * the stack may hold balls - HOLD A 1 s deploys anyway (not with RB / LB / RT held or the blocker not closed) ({@link #stackMaybeLoaded()}: set by
 * RB storage and RT, unknown = set at the start; cleared only by STACK EMPTY). Every button held when the TeleOp starts must be released first; while START is held nothing
 * else reacts (START + A / B are Driver Station chords).
 */
public class DriverMapLogic implements TeleOpBrain {
    public enum Gate { CLOSED, BACK_OFF, OPENING, OPEN, CLOSING, FAULT_CLOSING, FAULT }

    /** open: a lost gate (aim, flywheel dip, shot gate) pauses the feed at once; the blocker closes after this */
    public double pauseGraceS = 1.0;
    /** closing: kicker, indexer and flywheel dips still this long before BLOCK (BlockerSequence.stillS) */
    public double closeStillS = 0.30;
    /** a ball known at the kicker must give a dip within this much kicker-RUNNING time (BlockerSequence.firstDipS) */
    public double firstDipS = 0.40;
    /** RT: roller power IN (G407 load power) */
    public double rollerInPower = 0.4;
    /** HOLD Y this long = switch the target CELL (a shorter press = clear faults) */
    public double cellHoldS = 1.0;
    /** HOLD A this long = deploy the scoop even when balls may be inside */
    public double scoopOverrideS = 1.0;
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
    /** two clean pulls agree on a roller level within this (A) and rollerAgreeSpeedFrac -> CONFIRMED */
    public double learnMarginA = 0.15;
    public double rollerAgreeSpeedFrac = 0.10;
    /** settled = the mean speed of the last 3 readings within this share of the 3 before, and not rising. VERIFY */
    public double settleSpeedFrac = 0.04;
    /** a clean pull gives a level from its last settled readings (at least this many) */
    public int learnMinSettled = 4;
    /** the final powered reading: this much slower than this pull's settled readings = maybe loaded (at least; more
     * when the readings are noisier: 3 sigma of the settled readings' spread) */
    public double stopDipFrac = 0.10;
    /** spin-up / power-step current spike allowed over the confirmed level (A) on top of the grip threshold. VERIFY */
    public double startupAllowanceA = 0.5;
    /** readings of a pull / power step that may still carry the spin-up current spike. VERIFY */
    public int startupSamples = 3;
    /** while the rollers are not learned the gentle pull may run this long (rolling time) to settle and learn */
    public double rollerLearnMaxS = 1.5;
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
    private final HoldToConfirm poseHold, aHold;
    private TeleOpLogic.Inputs last = null;

    private FieldConstants.Cell cell = FieldConstants.Cell.AUDIENCE;
    private boolean aimMode = false, slow = false, forceRobotCentric = false, aimed = false, startChord = false;
    private boolean wasHealthy = true, wasInRange = true, packed = false, dpadLatch = false, yArmed = false, yHoldDone = false;
    private boolean backedOff = false, aOverrideArmed = false;
    private boolean ballAtTop = false, firstDipPending = false, emptyLatch = false, stackMaybe = true;
    private boolean lastRbFeed = false;
    // a hold control held when the TeleOp starts must be released first
    private boolean rtArmed, ltArmed, rbArmed, lbArmed, upArmed, downArmed, leftArmed, rightArmed;
    private double sticksIdleSince = Double.NaN, driveOffsetRad = 0, shooterRpmCmd = 0, turretTargetDeg = Double.NaN;
    private Gate gate = Gate.CLOSED;
    private double gateT = 0, lastMoveT = -1e9, lastDipT = -1e9, pausedSince = Double.NaN;
    private double idxRunSince = Double.NaN, idxStallSince = Double.NaN, lastClearT = -1e9, noteT = -1e9;
    private double lastKicker = 0, lastIndexer = 0, closedT = -1e9, packedT = -1e9, yDownT = Double.NaN;
    private double feedOkSince = Double.NaN, backOffRef = Double.NaN;
    private boolean lastRbWant = false;
    /** where the stack was when LB started reversing it (NaN = not reversed since) */
    private double lbTop = Double.NaN, stuckRef = Double.NaN, stuckFeedS = 0;
    private double topTicks = Double.NaN;
    private double preBackOffSince = Double.NaN, reverseStartT = Double.NaN;
    private double lastT = Double.NaN, kickRunS = 0;
    /** STACK EMPTY: new forward travel beyond emptyMax (the highest verified position) since the last dip */
    private double emptyTicks = 0, emptyMax = Double.NaN, emptyRollS = 0;
    private boolean lastRollersIn = false, lastRollersHealthy = true;
    private double rollerWatchUntil = -1e9, lastRollerPower = 0;
    private int grips = 0, segKey = Integer.MIN_VALUE, segAllN = 0;
    private double segAllAmps = 0;
    private boolean stopJudged = true, pullGripped = false, segSettled = false, lastRollersPulled = false;
    /** this segment's speeds (for the settle test) and its settled readings {amps, |vel|} (newest last) */
    private final java.util.ArrayDeque<Double> segVels = new java.util.ArrayDeque<>();
    private final java.util.ArrayDeque<double[]> segSettledReadings = new java.util.ArrayDeque<>();
    /** this segment's readings before it settled {amps, |vel|} (the spin-up: teaches the spin-up current) */
    private final java.util.ArrayDeque<double[]> segPre = new java.util.ArrayDeque<>();
    /** the free-running roller level per power (0.05 steps): provisional after one clean pull, confirmed by a second */
    private static final class RollerLevel {
        double amps, vel, spinK = Double.NaN;
        boolean confirmed;
    }

    private final java.util.Map<Integer, RollerLevel> rollerLevels = new java.util.HashMap<>();
    /** RB was held through a STACK EMPTY: no storage feed until it is released and pressed again */
    private boolean rbNeedsRelease = false, lastHasRollers = true, rollerLearnRejected = false;
    /** roller grips (current step + speed dip), configured like IntakeControl.gripDetector */
    private final org.firstinspires.ftc.teamcode.lr1.logic.CurrentStepDetector gripDetector =
            new org.firstinspires.ftc.teamcode.lr1.logic.CurrentStepDetector();
    private int tries = 0, shots = 0;
    private String gateFault = "", interlock, note = null;
    private int loop = 0;

    public DriverMapLogic(FieldConstants.Alliance alliance, TeleOpConfig cfg, ShotTable table) {
        this.alliance = alliance;
        this.cfg = cfg;
        this.table = table;
        this.scoop = new ScoopControl(cfg);
        this.scoop.doublePress = false;
        this.poseHold = new HoldToConfirm(cfg.holdPoseS);
        this.gripDetector.thresholdA = cfg.gripThresholdA;
        this.aHold = new HoldToConfirm(scoopOverrideS);
    }

    @Override
    public TeleOpLogic.Outputs update(TeleOpLogic.Inputs in) {
        TeleOpLogic.Outputs o = out;
        o.warnings.clear();
        o.rumbleMs = 0;
        o.zeroTurret = o.resetPoseToStart = o.clearFaults = o.clearTurretFault = false;
        o.scoop = ScoopControl.Cmd.NONE;
        o.turretLimp = false;
        double t = in.t;
        double dt = Double.isNaN(lastT) ? 0 : Math.max(0, Math.min(0.1, t - lastT));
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
        boolean sticksIdle = !dpad && sticksNeutral;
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

        // ---------- START: hold 1.5 s alone with the robot still = pose on the start mark ----------
        boolean otherButton = in.a || in.b || in.x || in.y || in.lb || in.rb || in.up || in.down || in.left
                || in.right || in.back || in.l3 || in.r3 || in.lt > 0.5 || in.rt > 0.5;
        if (in.start && !last.start) {
            startChord = otherButton;
        } else if (in.start) {
            startChord |= otherButton;
        }
        if (poseHold.update(t, in.start && !startChord, robotStill)) {
            o.resetPoseToStart = true;
            driveOffsetRad = 0;
            yaw.reset();
            stillYaw.reset();
            aimGate.reset();
            o.rumbleMs = Math.max(o.rumbleMs, 300);
            note(t, "POSE RESET: robot on the start mark");
        }
        if (in.start && !startChord && !robotStill) {
            note(t, "START: robot moving / turning - pose reset waits until it is STILL");
        }

        // ---------- taps ----------
        if (live && pressed(in.x, last.x)) {
            emptyLatch = false;
            if (!aimMode) {
                aimMode = true;
                aimGate.reset();
                o.rumbleMs = Math.max(o.rumbleMs, 150);
            }
        }
        if (live && pressed(in.b, last.b) && aimMode) {
            aimMode = false;
            aimGate.reset();
            o.rumbleMs = Math.max(o.rumbleMs, 150);
        }
        if (live && pressed(in.rb, last.rb) && rbArmed) {
            emptyLatch = false;
        }
        if (live && pressed(in.l3, last.l3)) {
            slow = !slow;
        }
        if (live && pressed(in.r3, last.r3)) {
            if (Double.isFinite(in.heading)) {
                driveOffsetRad = in.heading - FieldConstants.driverForwardRad(alliance);
                o.rumbleMs = Math.max(o.rumbleMs, 200);
                note(t, "R3: driver forward = robot front now");
            } else {
                note(t, "R3: no heading - not reset");
            }
        }
        if (live && pressed(in.back, last.back)) {
            forceRobotCentric = !forceRobotCentric;
        }
        // Y (one gesture): armed only by a fresh press outside START; HOLD 1 s = switch the CELL (at 1 s, or on a
        // release that crossed 1 s between two loops), a shorter press = clear faults on release - exactly one action
        if (!live) {
            yArmed = false;                                 // START chord: Y needs a release and a fresh press
        } else if (pressed(in.y, last.y)) {
            yArmed = true;
            yHoldDone = false;
            yDownT = t;
        }
        if (yArmed && in.y && !yHoldDone && t - yDownT >= cellHoldS) {
            switchCell(o, t);
            yHoldDone = true;
        }
        if (yArmed && !in.y) {
            if (!yHoldDone) {
                if (t - yDownT >= cellHoldS) {
                    switchCell(o, t);
                } else {
                    clearFaults(in, o, t, rt || lt || rb || lb);
                }
            }
            yArmed = false;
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
        if (dpad) {
            dpadLatch = true;
            double f = (up ? 1 : 0) - (down ? 1 : 0), l = (left ? 1 : 0) - (right ? 1 : 0);
            if (o.fieldCentric && (f != 0 || l != 0)) {
                double[] r = DriveMath.fieldToRobot(f, l, frameHeading, driverFwd);
                f = r[0];
                l = r[1];
            }
            double[] p = MecanumMix.mix(f, l, 0);
            double max = 0;
            for (double v : p) {
                max = Math.max(max, Math.abs(v));
            }
            for (int i = 0; i < 4; i++) {
                o.drive[i] = max > 1e-9 ? p[i] / max : 0;   // FULL speed: the fastest wheel at 1.0
            }
        } else {
            if (dpadLatch && sticksNeutral) {
                dpadLatch = false;                          // D-pad released: sticks drive again from neutral
            }
            if (dpadLatch) {
                java.util.Arrays.fill(o.drive, 0);
            } else {
                double[] d = DriveMath.drive(in.lx, in.ly, in.rx, o.fieldCentric, frameHeading, driverFwd, slow, cfg);
                System.arraycopy(d, 0, o.drive, 0, 4);
            }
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
        // OpMode gives it, else our command; "turning" = their speed is at least half the free speed for that power
        double pulledPower = Double.isFinite(in.rollerApplied) ? in.rollerApplied : lastRollerPower;
        boolean rollersPulled = pulledPower > 0;
        double freeVel = Math.abs(pulledPower) * LR1Config.freeTicksPerS(LR1Config.ROLLERS);
        boolean rollersTurning = rollersPulled && (!Double.isFinite(in.rollerVel) || Math.abs(in.rollerVel) >= 0.5 * freeVel);
        // GRIPS (as IntakeControl): roller current step + speed dip while they pull IN (gentle pull or RT), watched for
        // two detector windows after they stop. A grip = a ball in the robot: "maybe loaded", and the STACK EMPTY window
        // (incl. the gentle pull) starts again, so the pull runs gripToNipS after the LAST grip.
        // ONE consistent sample: current, speed and the power applied when they were read (the OpMode reads them BEFORE
        // its new write). Without a paired speed the loop-start speed is used only if the power did not change, else
        // the sample is skipped. Only INWARD samples (power > 0) go to the detector; a reverse one ends the watch.
        double samplePower = Double.isFinite(in.rollerAmpsPower) ? in.rollerAmpsPower : pulledPower;
        double sampleVel = Double.isFinite(in.rollerSampleVel) ? in.rollerSampleVel
                : samplePower == pulledPower ? in.rollerVel : Double.NaN;
        if (samplePower < 0 || pulledPower < 0) {
            rollerWatchUntil = -1e9;
        }
        boolean watchGrips = (rollersPulled || t <= rollerWatchUntil) && pulledPower >= 0 && samplePower >= 0;
        boolean sampleOk = samplePower > 0 && Double.isFinite(in.rollerAmps) && Double.isFinite(sampleVel);
        if (sampleOk && sampleVel < 0) {
            // still turning OUT after a reverse (LT): the reversing current is no grip, and nothing can be gripped yet
            sampleOk = false;
            gripDetector.reset();
            newRollerSegment(powerKey(samplePower));
        }
        double absVel = Math.abs(sampleVel);
        int key = powerKey(samplePower);
        double thr = gripDetector.thresholdA;
        if (rollersPulled && !lastRollersPulled) {
            // a NEW pull (as soon as power is applied, before its first paired reading): a fresh segment
            newRollerSegment(powerKey(pulledPower));
            pullGripped = false;
            stopJudged = false;
        }
        // SELF-REFERENCED (rounds 17 / 18): judged against THIS robot's own readings - this pull's settled readings, or
        // a CONFIRMED level (two clean pulls that agreed) for that power - never against absolute nominals.
        // The FINAL powered reading after the rollers stopped is judged alone, once, whenever it arrives (no deadline)
        if (sampleOk && !rollersPulled && !stopJudged) {
            stopJudged = true;
            RollerLevel lv = confirmedLevel(key);
            boolean grip = false;
            boolean ownRef = segKey == key && segSettledReadings.size() >= 3;
            if (ownRef) {
                double[] m = meanOf(segSettledReadings, segSettledReadings.size());
                double[] sd = sdOf(segSettledReadings, m);
                // half a threshold / stopDipFrac, or 3 sigma of this pull's own reading noise if that is more
                double ampsLimit = Math.max(0.5 * thr, 3 * sd[0]);
                double dipLimit = Math.max(stopDipFrac, m[1] > 0 ? 3 * sd[1] / m[1] : 0);
                grip = in.rollerAmps - m[0] > ampsLimit || absVel < (1 - dipLimit) * m[1];
            }
            if (lv != null) {
                if (segKey == key && segSettled) {
                    grip |= in.rollerAmps - lv.amps > thr;  // round 19: the confirmed level too
                } else {
                    // still spinning up (a short tap): the current beyond the confirmed level AND the learned spin-up
                    // current for that speed; a full threshold, + a quarter of the startup allowance in the first
                    // readings (conservative: the stop reading is the last chance to see it)
                    double limit = segKey == key && segAllN >= startupSamples ? thr : thr + 0.25 * startupAllowanceA;
                    grip |= spinExcess(lv, in.rollerAmps, absVel) > limit;
                }
            } else if (!ownRef && segKey == key && segAllN >= 2 && in.rollerAmps - segAllAmps / segAllN > thr) {
                grip = true;
            }
            if (grip) {
                // maybe loaded - but the pull's settled readings before it were clean: they may still teach the level
                markGrip();
                grips++;
            }
        }
        if (!rollersPulled && lastRollersPulled) {
            learnFromPull();                                // the pull ended: a CLEAN one teaches the free level
        }
        lastRollersPulled = rollersPulled;
        boolean gripSuspected = false;
        if (watchGrips && sampleOk) {
            if (key != segKey) {
                newRollerSegment(key);                      // a power step: settle again
            }
            segAllN++;
            segAllAmps += in.rollerAmps;
            if (!segSettled && segPre.size() < 40) {
                segPre.addLast(new double[]{in.rollerAmps, absVel});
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
            // the detector always sees the readings (its windows are full when the speed settles); its speed-dip
            // criterion and its edges count only once settled - before that (spin-up, a power step, a current
            // spike) a grip is judged on the current against the CONFIRMED level for this power + the startup allowance
            gripDetector.requireVelDip = true;
            boolean edge = gripDetector.update(t, in.rollerAmps, absVel);
            RollerLevel lv = confirmedLevel(key);
            if (segSettled) {
                // round 19: a reading a threshold over the CONFIRMED level is a grip too (a ball gripping as the
                // spin-up ends gives no clean step against the falling spin-up current); never a settled reference
                if (edge || (lv != null && in.rollerAmps - lv.amps > thr)) {
                    rollerGrip();
                } else {
                    segSettledReadings.addLast(new double[]{in.rollerAmps, absVel});
                    while (segSettledReadings.size() > 8) {
                        segSettledReadings.removeFirst();
                    }
                }
                gripSuspected = Double.isFinite(gripDetector.step()) && gripDetector.step() > 0.5 * thr;
            } else if (edge && (lv == null || in.rollerAmps - lv.amps > startupAllowanceA)) {
                // round 19: an edge (current step AND speed dip - a spin-up gives no dip) before the speed settled is
                // kept: over the expected transient (confirmed level + the startup allowance), or no level to judge
                rollerGrip();
            } else if (lv != null) {
                // spinning up: the current beyond the confirmed level and the learned spin-up current for this speed;
                // the first startupSamples readings may carry an extra spike: + the startup allowance
                double limit = segAllN <= startupSamples ? thr + startupAllowanceA : thr;
                if (spinExcess(lv, in.rollerAmps, absVel) > limit) {
                    rollerGrip();
                }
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

        // while the rollers are not learned yet each window's gentle pull runs the full rollerLearnMaxS (rolling time):
        // a slow spin-up looks "settled" within the speed noise long before it is free running, so the level is learned
        // from the end of a long pull; STACK EMPTY waits for it - "maybe loaded" stays anyway until learned (round 19)
        boolean learnPull = in.hasRollers && !rollersLearned() && emptyRollS < rollerLearnMaxS;

        // ---------- scoop (before the feed: its command loop and the whole swing stop the indexer + rollers) ----------
        boolean scoopBusy = false;
        if (in.hasScoop) {
            ScoopControl.Cmd adv = scoop.advance(t);        // STOWING -> STOWED etc. first: judge the press on THIS state
            boolean press = live && pressed(in.a, last.a);
            boolean deployNext = scoop.state() == ScoopControl.State.STOWED;
            boolean feedHeld = rb || lb || rt;
            if (press) {
                aOverrideArmed = false;
                if (deployNext && feedHeld) {
                    press = false;
                    note(t, "SCOOP: release RB / LB / RT first");
                } else if (deployNext && stackMaybe) {
                    press = false;
                    aOverrideArmed = true;
                    note(t, "SCOOP: balls may be inside - hold A 1 s to deploy anyway");
                }
            }
            if (!in.a || !live) {
                aOverrideArmed = false;
            }
            if (aHold.update(t, live && in.a && aOverrideArmed, true)) {
                aOverrideArmed = false;
                if (deployNext && !feedHeld && gate == Gate.CLOSED && !scoop.moving()) {
                    press = true;                           // the driver's deliberate override
                    note(t, "SCOOP: deployed anyway (balls may be inside)");
                } else {
                    note(t, "SCOOP: not now (RB / LB / RT held or the blocker not closed)");
                }
            }
            ScoopControl.Cmd cmd = scoop.update(t, press, 0, gate != Gate.CLOSED && gate != Gate.FAULT, true, false);
            o.scoop = cmd != ScoopControl.Cmd.NONE ? cmd : adv;
            scoopBusy = scoop.moving() || o.scoop == ScoopControl.Cmd.DEPLOY || o.scoop == ScoopControl.Cmd.STOW;
        }

        // ---------- interlocks ----------
        interlock = ShootInterlock.reason(in.hasBlocker, in.hasKicker, in.hasIndexer, in.hasShooter, in.hasTurret,
                in.turretZeroed, in.turretFault, in.shooterFault, in.indexerFault);
        if (interlock == null && !healthy) {
            interlock = "NO SHOOTING: pose unhealthy / not set (START hold = pose reset)";
        }
        if (interlock == null && scoop.moving()) {
            interlock = "NO SHOOTING: scoop moving";
        }

        // ---------- turret: aim mode = track the CELL; else HOME (180, the mark). Never before the zero ----------
        boolean turretOk = in.turretZeroed && Double.isFinite(in.turretDeg) && in.turretFault == null;
        double wantedDeg = Double.NaN, ff = 0;
        if (aimMode && healthy) {
            wantedDeg = solver.turretWantedDeg;
            turretTargetDeg = solver.turretLegalDeg;
            if (solver.turretInRange) {
                ff = cfg.turretKv * solver.turretRateDegS;
            } else if (Double.isFinite(in.turretDeg)) {
                // dead zone around forward: wait at the soft limit on the turret's own side (no 10 <-> 350 flips)
                turretTargetDeg = in.turretDeg <= TurretMath.MARK_DEG ? TurretMath.MIN_DEG : TurretMath.MAX_DEG;
            }
        } else {
            turretTargetDeg = TurretMath.MARK_DEG;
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
        boolean loadRange = turretOk && TurretMath.inLoadRange(in.turretDeg);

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

        // ---------- blocker gate ----------
        boolean keepOpen = aimMode && interlock == null && aimed && inRange && loadRange && !emptyLatch;
        boolean hardClose = !(aimMode && interlock == null && inRange);
        boolean feedOk = keepOpen && readyNow && shotGeomOk && dips.baselineValid() && !dip;
        boolean idxMoving = Double.isFinite(in.idxVel) && Math.abs(in.idxVel) >= cfg.packStallTicksPerS;
        if (lastKicker != 0 || lastIndexer != 0 || idxMoving) {
            lastMoveT = t;
        }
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
                stuckFeedS += dt;
            }
        } else {
            stuckRef = Double.NaN;
            stuckFeedS = 0;
        }
        boolean ballReachable = !backedOff;
        if (gate == Gate.OPEN && lastKicker != 0 && ballReachable) {
            kickRunS += dt;                                 // the first-dip clock runs only while a ball can leave
        }
        // RT intake this loop (decided BEFORE the STACK EMPTY check): a new ball may come in behind the stack
        boolean rollersOk = rollersHealthy && !scoopBusy;
        boolean rtIntake = rollersOk && rt && !lt;
        if (rtIntake) {
            resetEmpty();
        }
        // STACK EMPTY by distance: only travel beyond the highest verified position counts (RB feeding, back at the
        // kicker, not below where LB took the stack from); any rocking / standing still adds nothing. A ball left in
        // the rollers' grip: the distance only starts counting once the rollers have run gripToNipS in this window
        // (RB with the blocker open runs them in gently), so such a ball is at the nip before the window counts
        if (gate == Gate.OPEN && lastRbFeed && ballReachable && Double.isNaN(lbTop) && Double.isFinite(in.idxTicks)) {
            if (rollersTurning) {
                emptyRollS += dt;                           // only time the rollers really pulled and turned
            }
            // NO rollers at all: nothing can be in their grip - the wait counts as met. FAULTED rollers: a ball may be
            // stuck in their grip - the wait is never met (no STACK EMPTY until they work again and a clean window ends)
            boolean rollerWaitDone = !in.hasRollers || (emptyRollS >= cfg.gripToNipS && !gripSuspected && !learnPull);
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
                    if (backedOff) {
                        preBackOffSince = Double.NaN;
                        enter(Gate.OPENING, t);             // still backed off from the last try: no second back-off
                        break;
                    }
                    // the stack must be still before the back-off (RB at load power may still push it): hold the
                    // load and wait for it, at most preBackOffMaxS
                    boolean moving = lastIndexer != 0
                            || (Double.isFinite(in.idxVel) && Math.abs(in.idxVel) > cfg.packStallTicksPerS);
                    if (Double.isNaN(preBackOffSince)) {
                        preBackOffSince = t;
                    }
                    if (moving && t - preBackOffSince < preBackOffMaxS) {
                        break;
                    }
                    preBackOffSince = Double.NaN;
                    if (Double.isNaN(backOffRef)) {
                        backOffRef = in.idxTicks;           // an aborted try keeps its reference
                    }
                    reverseStartT = Double.NaN;
                    enter(Gate.BACK_OFF, t);
                } else {
                    preBackOffSince = Double.NaN;
                }
                break;
            case BACK_OFF:
                if (Double.isFinite(in.idxVel) && Double.isFinite(in.idxTicks)) {
                    if (in.idxVel > cfg.packStallTicksPerS) {
                        // still coasting forward (a late reading, a slow motor): the stack went further up
                        backOffRef = Double.isFinite(backOffRef) ? Math.max(backOffRef, in.idxTicks) : in.idxTicks;
                    } else if (in.idxVel < -cfg.packStallTicksPerS && Double.isNaN(reverseStartT)) {
                        reverseStartT = t;                  // the 0.5 s timeout counts from real reverse motion
                    }
                }
                // a cancel first (the blocker never left BLOCK: no fault), then the deadlines (an expired back-off
                // faults even if this late sample shows the travel), then the travel
                boolean expired = (!Double.isNaN(reverseStartT)
                        && t - reverseStartT >= LR1Config.BLOCKER_BACKOFF_TIMEOUT_S) || t - gateT >= backOffCapS;
                if (!keepOpen) {
                    enter(Gate.CLOSED, t);
                } else if (expired) {
                    gateFault = "BACK-OFF: indexer did not move back - jammed / encoder?";
                    enter(Gate.FAULT, t);
                    o.rumbleMs = Math.max(o.rumbleMs, 800);
                } else if (Double.isFinite(in.idxTicks) && Double.isFinite(backOffRef)
                        && backOffRef - in.idxTicks >= LR1Config.INDEXER_BACKOFF_TICKS) {
                    backedOff = true;
                    // readiness again before RETRACT (review 1 #6) and no LB: else stay BLOCKED (backed off) and
                    // start over once LB is released
                    enter(feedOkSteady && !lb ? Gate.OPENING : Gate.CLOSED, t);   // the full gate, steady
                }
                break;
            case OPENING:
                if (hardClose) {
                    enter(Gate.CLOSING, t);
                } else if (t - gateT >= LR1Config.BLOCKER_DWELL_S) {
                    enter(Gate.OPEN, t);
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
                if (hardClose) {
                    enter(Gate.CLOSING, t);
                } else if (stuckFeedS >= stuckS) {
                    // the stack does not come back to the kicker: a jam - NOT an empty robot (stackMaybe stays)
                    gateFault = "FEED STUCK: RB could not bring the stack back to the kicker - jam? (Y clears)";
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
                } else if (emptyTicks >= emptyTravelTicks() && !rtIntake) {
                    emptyLatch = true;                      // the whole path moved with no ball: the stack is empty
                    rbNeedsRelease = rb;                    // RB held through it: no storage feed until a fresh press
                    // ... but "balls may be inside" is cleared only when the rollers' grip judgement had a CONFIRMED
                    // level (two clean pulls); while they are still learning the robot stays "maybe loaded"
                    if (rollersLearned()) {
                        stackMaybe = false;
                        note(t, "STACK EMPTY: blocker closes (RB / X again to reopen)");
                    } else {
                        note(t, "STACK EMPTY - ROLLERS LEARNING: still 'maybe loaded' (scoop: HOLD A)");
                    }
                    ballAtTop = false;
                    enter(Gate.CLOSING, t);
                } else if (!feedOk && t - pausedSince >= pauseGraceS) {
                    enter(Gate.CLOSING, t);
                }
                break;
            case CLOSING:
            case FAULT_CLOSING:
                if (t - lastMoveT >= closeStillS && t - lastDipT >= closeStillS) {
                    enter(gate == Gate.CLOSING ? Gate.CLOSED : Gate.FAULT, t);
                    closedT = t;
                }
                break;
            default:
                break;
        }
        o.blockerRetract = gate == Gate.OPENING || gate == Gate.OPEN || gate == Gate.CLOSING
                || gate == Gate.FAULT_CLOSING;
        o.kicker = gate == Gate.OPEN && feedOk ? LR1Config.KICKER_FEED_POWER : 0;

        // ---------- indexer (manual; the gate owns it while backing off / opening / paused / closing) ----------
        boolean idxOk = in.hasIndexer && in.indexerFault == null;
        settling = t - closedT < closeStillS;
        if (!rb) {
            packed = false;
            rbNeedsRelease = false;
        }
        double idx = 0;
        boolean rbFeed = false;
        if (gate == Gate.BACK_OFF) {
            idx = -LR1Config.INDEXER_BACKOFF_POWER;
        } else if (gate == Gate.OPEN) {
            if (rb && !lb && o.kicker != 0 && loadRange && !packedResting(t)) {
                idx = cfg.feedIndexerPower;                 // feed only while the kicker takes the balls
                rbFeed = true;
            }
        } else if ((gate == Gate.CLOSED || gate == Gate.FAULT) && !settling) {
            if (rb && !lb) {
                boolean holdForBackOff = gate == Gate.CLOSED && !Double.isNaN(preBackOffSince);
                idx = loadRange && !packedResting(t) && !holdForBackOff && !rbNeedsRelease ? cfg.indexerLoadPower : 0;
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
            boolean stalled = Double.isFinite(in.idxVel) && Math.abs(in.idxVel) < cfg.packStallTicksPerS;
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
        lastRbWant = gate == Gate.OPEN && rb && !lb && o.kicker != 0;

        // ---------- rollers (manual; off while the scoop swings; RB with the blocker open: gently IN) ----------
        // one gentle pull per STACK EMPTY window (just long enough for a gripped ball to reach the nip); after that no
        // new ball can come in without RT, so the distance that follows is about the balls already inside
        boolean feedRollers = gate == Gate.OPEN && rb && !lb && o.kicker != 0
                && (emptyRollS < cfg.gripToNipS || gripSuspected || learnPull);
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
        warnings(in, o, healthy, t, rb, rt, loadRange, turretOk, tooClose);
        last = copyButtons(in);
        return o;
    }

    /** STACK EMPTY distance: the whole nip -> kicker path plus one ball pitch, in indexer encoder ticks */
    public double emptyTravelTicks() {
        return (cfg.nipToKickerPitches + 1) * cfg.ballPitchMm * cfg.indexerTicksPerMm;
    }

    /** STACK EMPTY travel (every dip, RT, LB, entering OPEN) */
    private void resetEmpty() {
        emptyTicks = 0;
        emptyMax = Double.NaN;
        emptyRollS = 0;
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

    private RollerLevel confirmedLevel(int key) {
        RollerLevel lv = rollerLevels.get(key);
        return lv != null && lv.confirmed ? lv : null;
    }

    /** current over the confirmed level beyond the learned spin-up current for that speed (NaN spin-up: none known) */
    private double spinExcess(RollerLevel lv, double amps, double vel) {
        double deficit = lv.vel > 0 ? Math.max(0, 1 - vel / lv.vel) : 0;
        double spin = deficit > spinDeficitFrac && Double.isFinite(lv.spinK) ? lv.spinK * deficit : 0;
        return amps - lv.amps - spin;
    }

    private void newRollerSegment(int key) {
        segPre.clear();
        segKey = key;
        segAllN = 0;
        segAllAmps = 0;
        segSettled = false;
        segVels.clear();
        segSettledReadings.clear();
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
     * A pull ended. A CLEAN one (no grip, settled, >= learnMinSettled settled readings, no step going on) gives a level
     * from its last settled readings: the first is PROVISIONAL; a second clean pull agreeing within learnMarginA /
     * rollerAgreeSpeedFrac CONFIRMS it (a disagreeing one replaces the provisional level - a load from the first reading
     * of a cold start cannot become the reference on its own). A confirmed level only follows agreeing clean pulls.
     */
    private void learnFromPull() {
        if (pullGripped || !segSettled || segSettledReadings.size() < learnMinSettled) {
            return;
        }
        if (Double.isFinite(gripDetector.step()) && Math.abs(gripDetector.step()) >= 0.5 * gripDetector.thresholdA) {
            return;
        }
        double[] m = meanOf(segSettledReadings, segSettledReadings.size());
        double power = segKey / 20.0, nominalVel = power * LR1Config.freeTicksPerS(LR1Config.ROLLERS);
        double maxA = cfg.rollerFreeAmpsMax * power / cfg.feedRollerPower;
        if (!(m[0] > 0.05 && m[0] <= maxA && m[1] >= cfg.rollerFreeSpeedMinFrac * nominalVel)) {
            rollerLearnRejected = true;                     // round 19: outside the bench anchor - never a reference
            return;
        }
        rollerLearnRejected = false;
        // the spin-up current per unit of speed deficit, from this clean pull's spin-up readings
        double kSum = 0;
        int kN = 0;
        for (double[] r : segPre) {
            double deficit = 1 - r[1] / m[1];
            if (deficit >= 0.2) {
                kSum += (r[0] - m[0]) / deficit;
                kN++;
            }
        }
        double spinK = kN > 0 ? Math.max(0, kSum / kN) : Double.NaN;
        RollerLevel lv = rollerLevels.get(segKey);
        boolean agrees = lv != null && Math.abs(m[0] - lv.amps) <= learnMarginA
                && Math.abs(m[1] - lv.vel) <= rollerAgreeSpeedFrac * lv.vel;
        if (Double.isFinite(spinK) && lv != null) {
            lv.spinK = Double.isFinite(lv.spinK) ? lv.spinK + 0.5 * (spinK - lv.spinK) : spinK;
        }
        if (lv == null) {
            lv = new RollerLevel();
            lv.amps = m[0];
            lv.vel = m[1];
            lv.spinK = spinK;
            rollerLevels.put(segKey, lv);
        } else if (!lv.confirmed) {
            if (agrees) {
                lv.amps = (lv.amps + m[0]) / 2;
                lv.vel = (lv.vel + m[1]) / 2;
                lv.confirmed = true;
                if (segKey == powerKey(cfg.feedRollerPower)) {
                    resetEmpty();                           // this window's (longer) pull came before the level
                }
            } else {
                lv.amps = m[0];                             // a new provisional level, to be confirmed
                lv.vel = m[1];
            }
        } else if (agrees) {
            lv.amps += 0.2 * (m[0] - lv.amps);
            lv.vel += 0.2 * (m[1] - lv.vel);
        }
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

    private void clearFaults(TeleOpLogic.Inputs in, TeleOpLogic.Outputs o, double t, boolean feedHeld) {
        if (gate != Gate.CLOSED && gate != Gate.FAULT) {
            note(t, "Y: not while the blocker is open");
            return;
        }
        if (feedHeld) {
            note(t, "Y: release RT / LT / RB / LB first");    // a stall would be re-commanded at once
            return;
        }
        if (t - lastClearT < cfg.clearFaultsEveryS) {
            note(t, "Y: wait 2 s between clears");
            return;
        }
        lastClearT = t;
        o.clearFaults = true;                                // the OpMode resets shooter / indexer / roller guards
        if (gate == Gate.FAULT) {
            gate = Gate.CLOSED;
        }
        gateFault = "";
        packed = false;
        resetStuck();
        note(t, "Y: faults cleared");
        if (in.turretFaultKind != TurretGuard.Fault.NONE) {
            String no = turretClear.refusal(in.turretFaultKind, in.turretZeroTrusted);
            if (no == null) {
                turretClear.use();
                o.clearTurretFault = true;
                note(t, "TURRET CURRENT cleared (" + turretClear.remaining() + " Y clears left)");
            } else {
                note(t, "Y: " + no);
                o.rumbleMs = Math.max(o.rumbleMs, 300);
            }
        }
    }

    private void warnings(TeleOpLogic.Inputs in, TeleOpLogic.Outputs o, boolean healthy, double t, boolean rb,
                          boolean rt, boolean loadRange, boolean turretOk, boolean tooClose) {
        List<String> w = o.warnings;
        if (!healthy) {
            w.add("POSE UNHEALTHY / NOT SET: robot-centric, no aim (START hold 1.5 s on the start mark)");
        }
        if (in.hasTurret && !in.turretZeroed) {
            w.add("TURRET NOT ZEROED: it does not move, no aim (INIT: turret on the mark, HOLD X)");
        }
        if (aimMode) {
            if (healthy && !solver.turretInRange) {
                w.add(String.format(Locale.US, "OUT OF TURRET RANGE: wants %.0f deg (10..350) - turn the robot",
                        solver.turretWantedDeg));
            } else if (healthy && turretOk && !loadRange) {
                w.add(String.format(Locale.US, "TURRET %.0f deg outside 90..270: blocker shut - turn the robot",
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
        if (rb && !loadRange && in.indexerFault == null) {
            w.add(in.turretZeroed ? "RB: turret outside the LOAD RANGE (90..270) - indexer holds"
                    : "RB: turret not zeroed - indexer holds");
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
        if (!rollersLearned() && in.hasRollers) {
            w.add(rollerLearnRejected ? "ROLLERS LEARNING: free level too high / slow (ball pressing? check rollers)"
                    : "ROLLERS LEARNING: shoot a volley; until then 'maybe loaded' (scoop: HOLD A)");
        }
        if (note != null && t - noteT < 2.0) {
            w.add(note);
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
    }

    @Override
    public List<String> describe(TeleOpLogic.Inputs in) {
        List<String> l = new ArrayList<>();
        l.add("TARGET: " + cell + " CELL   (HOLD Y 1 s = switch)");
        l.add(String.format(Locale.US, "AIM %s  blocker %s  %s", aimMode ? "ON (B = off)" : "off (X = on)", gate,
                aimed ? "AIMED" : "not aimed"));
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

    /** the roller level for a power (NaN = none yet) and whether two clean pulls confirmed it */
    public double rollerLevelAmps(double power) {
        RollerLevel lv = rollerLevels.get(powerKey(power));
        return lv == null ? Double.NaN : lv.amps;
    }

    public boolean rollerLevelConfirmed(double power) {
        RollerLevel lv = rollerLevels.get(powerKey(power));
        return lv != null && lv.confirmed;
    }

    /** the gentle-pull level is confirmed (or there are no rollers): STACK EMPTY may clear "maybe loaded" */
    /** the learned spin-up current per unit speed deficit at that power (NaN = none) */
    public double rollerSpinK(double power) {
        RollerLevel lv = rollerLevels.get(powerKey(power));
        return lv == null ? Double.NaN : lv.spinK;
    }

    public boolean rollersLearned() {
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
                dips.baselineValid() ? 1 : 0, interlock == null ? (gateFault.isEmpty() ? "" : gateFault) : interlock};
    }

    @Override
    public boolean busy() {
        return gate != Gate.CLOSED && gate != Gate.FAULT;
    }

    /** gamepad layout for the INIT screen (short lines: the driver reads them) */
    public static String[] gamepadDiagram() {
        return new String[]{
                "LT rollers OUT      RT rollers IN",
                "LB indexer REV      RB indexer IN",
                "L stick drive (field)   R stick X turn",
                "D-pad FULL speed (field), release = stop",
                "X AIM ON   B AIM OFF (turret home)",
                "A scoop (HOLD A 1 s: deploy anyway)",
                "Y tap: clear faults",
                "HOLD Y 1 s: CELL AUDIENCE / REAR",
                "L3 slow   R3 fwd = robot front",
                "BACK field/robot   START hold 1.5 s: POSE"
        };
    }
}
