package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.AimGate;
import org.firstinspires.ftc.teamcode.lr1.logic.HoldToConfirm;
import org.firstinspires.ftc.teamcode.lr1.logic.MecanumMix;
import org.firstinspires.ftc.teamcode.lr1.logic.ShootInterlock;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretFaultClear;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretGuard;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The 5 Dec driver map (driver's sheet + coach answers, README_LR1.md "TeleOp"), as pure Java: the same
 * {@link TeleOpLogic.Inputs} in and {@link TeleOpLogic.Outputs} out as {@link TeleOpLogic}, so LR1TeleOpBase can run
 * either. Unit tested + simulated (DriverMapLogicTest, DriverMapSimTest).
 *
 * <pre>
 * Gamepad 1 (one driver)        does
 * left stick / right stick X    drive + slide FIELD-centric (robot-centric while the pose is unhealthy) / turn
 * RT / LT (hold)                rollers IN / OUT
 * RB / LB (hold)                indexer IN (storage behind the closed blocker, or feed when it is open) / REVERSE
 * D-pad (hold)                  FULL speed, field-centric (up = away from the driver); sticks ignored; release = stop
 * A                             scoop deploy / stow (also while driving)
 * X                             AIM MODE ON: flywheel to the table RPM, turret tracks the CELL; the blocker opens by
 *                               itself when aimed + flywheel ready + target in turret range (kicker runs, RB shoots)
 * B                             AIM MODE OFF: flywheel off, blocker closes (feed still first), turret HOME (180)
 * L3 / R3                       slow drive on / off  /  driver "forward" = where the robot front points now
 * START (hold 1.5 s, still)     RESET POSE: the robot is on the start mark
 * BACK                          field-centric / robot-centric
 * Y                             clear faults
 * </pre>
 * The blocker ("gate") never closes on a moving feed: CLOSING stops the kicker and the indexer first and closes only
 * after both have been still for {@link #closeStillS}. Opening backs the indexer off first (as BlockerSequence:
 * ball 1 must not press on the pin) and the kicker waits for the blocker dwell. A flywheel dip after a ball pauses the
 * kicker, and so does a lost aim (kicker + indexer stop in the same loop); the blocker stays open for at most
 * {@link #pauseGraceS}, then closes. Range / pose / aim mode / interlock lost = close at once (feed first). The
 * indexer pushes IN only with the turret zeroed and inside the LOAD RANGE (90..270) and stops itself when the stack
 * is packed (before MotorGuard's 0.3 s stall rule). Every button held when the TeleOp starts must be released first;
 * while START is held nothing else reacts (START + A / B are Driver Station chords).
 */
public class DriverMapLogic implements TeleOpBrain {
    public enum Gate { CLOSED, BACK_OFF, OPENING, OPEN, CLOSING, FAULT }

    /**
     * open: aim lost or a flywheel dip (ball out) stops the kicker and the indexer AT ONCE but keeps the blocker open
     * this long (BlockerSequence's pause), so a steering correction does not cost a full close / back-off / dwell
     */
    public double pauseGraceS = 1.0;
    /** closing: kicker and indexer still this long before BLOCK (BlockerSequence.stillS) */
    public double closeStillS = 0.30;
    /** RT: roller power IN (G407 load power) */
    public double rollerInPower = 0.4;

    public final TeleOpConfig cfg;
    public final FieldConstants.Alliance alliance;
    public final ShotTable table;
    public final ShotSolver solver = new ShotSolver();
    public final ScoopControl scoop;
    public final AimGate aimGate = new AimGate();
    public final TurretFaultClear turretClear = new TurretFaultClear();
    private final RateEstimator yaw = new RateEstimator(0.05, true);
    private final TeleOpLogic.Outputs out = new TeleOpLogic.Outputs();
    private final HoldToConfirm poseHold;
    private TeleOpLogic.Inputs last = null;

    private FieldConstants.Cell cell = FieldConstants.Cell.AUDIENCE;
    private boolean aimMode = false, slow = false, forceRobotCentric = false, aimed = false, startChord = false;
    private boolean wasHealthy = true, wasInRange = true, packed = false;
    // a hold control held when the TeleOp starts must be released first
    private boolean rtArmed, ltArmed, rbArmed, lbArmed, upArmed, downArmed, leftArmed, rightArmed;
    private double sticksIdleSince = Double.NaN, driveOffsetRad = 0, shooterRpmCmd = 0, turretTargetDeg = Double.NaN;
    private Gate gate = Gate.CLOSED;
    private double gateT = 0, backOffStart = Double.NaN, lastMoveT = -1e9, pausedSince = Double.NaN;
    private double idxRunSince = Double.NaN, idxStallSince = Double.NaN, lastClearT = -1e9, noteT = -1e9;
    private double lastKicker = 0, lastIndexer = 0, closedT = -1e9, packedT = -1e9;
    private String gateFault = "", interlock, note = null;
    private int loop = 0;

    public DriverMapLogic(FieldConstants.Alliance alliance, TeleOpConfig cfg, ShotTable table) {
        this.alliance = alliance;
        this.cfg = cfg;
        this.table = table;
        this.scoop = new ScoopControl(cfg);
        this.scoop.doublePress = false;
        this.poseHold = new HoldToConfirm(cfg.holdPoseS);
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
        boolean sticksIdle = !dpad && DriveMath.deadband(in.lx, cfg.stickDeadband) == 0
                && DriveMath.deadband(in.ly, cfg.stickDeadband) == 0
                && DriveMath.deadband(in.rx, cfg.stickDeadband) == 0;
        if (!sticksIdle) {
            sticksIdleSince = Double.NaN;
        } else if (Double.isNaN(sticksIdleSince)) {
            sticksIdleSince = t;
        }
        // "robot still" exactly as TeleOpLogic: measured speed when there is one, else the drive idle for a while
        boolean velKnown = Double.isFinite(vx) && Double.isFinite(vy);
        boolean robotStill = sticksIdle && (velKnown
                ? Math.hypot(vx, vy) <= cfg.stillSpeedInPerS
                        && (!healthy || Math.abs(Math.toDegrees(yawRate)) <= cfg.stillYawDegS)
                : t - sticksIdleSince >= cfg.idleNoVelocityS);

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
            aimGate.reset();
            o.rumbleMs = Math.max(o.rumbleMs, 300);
            note(t, "POSE RESET: robot on the start mark");
        }
        if (in.start && !startChord && !robotStill) {
            note(t, "START: robot moving - pose reset waits until it is STILL");
        }

        // ---------- taps ----------
        if (live && pressed(in.x, last.x) && !aimMode) {
            aimMode = true;
            aimGate.reset();
            o.rumbleMs = Math.max(o.rumbleMs, 150);
        }
        if (live && pressed(in.b, last.b) && aimMode) {
            aimMode = false;
            aimGate.reset();
            o.rumbleMs = Math.max(o.rumbleMs, 150);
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
        if (live && pressed(in.y, last.y)) {
            clearFaults(in, o, t, rt || lt || rb || lb);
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
            double[] d = DriveMath.drive(in.lx, in.ly, in.rx, o.fieldCentric, frameHeading, driverFwd, slow, cfg);
            System.arraycopy(d, 0, o.drive, 0, 4);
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
        if (wantRpm == 0 || shooterRpmCmd == 0 || Math.abs(wantRpm - shooterRpmCmd) >= cfg.rpmUpdateStep) {
            shooterRpmCmd = Math.min(LR1Config.SHOOTER_MAX_RPM, wantRpm);
        }
        o.shooterRpm = shooterRpmCmd;
        boolean readyNow = in.shooterReady && in.shooterFault == null && Double.isFinite(in.shooterRpm)
                && shooterRpmCmd > 0 && Math.abs(in.shooterTargetRpm - shooterRpmCmd) < 0.5;

        // ---------- blocker gate (feed stops FIRST; closes only when the feed is still) ----------
        boolean keepOpen = aimMode && interlock == null && aimed && inRange;
        boolean idxMoving = Double.isFinite(in.idxVel) && Math.abs(in.idxVel) >= cfg.packStallTicksPerS;
        if (lastKicker != 0 || lastIndexer != 0 || idxMoving) {
            lastMoveT = t;
        }
        boolean feedOk = readyNow && aimed;                // kick only now; else pause (feed stops this loop)
        if (feedOk) {
            pausedSince = Double.NaN;
        } else if (Double.isNaN(pausedSince)) {
            pausedSince = t;
        }
        boolean hardClose = !(aimMode && interlock == null && inRange);
        switch (gate) {
            case CLOSED:
                if (keepOpen && readyNow) {
                    backOffStart = in.idxTicks;
                    enter(Gate.BACK_OFF, t);
                }
                break;
            case BACK_OFF:
                if (!keepOpen) {
                    enter(Gate.CLOSED, t);                  // the blocker never left BLOCK
                } else if (Double.isFinite(in.idxTicks) && Double.isFinite(backOffStart)
                        && backOffStart - in.idxTicks >= LR1Config.INDEXER_BACKOFF_TICKS) {
                    enter(Gate.OPENING, t);
                } else if (t - gateT >= LR1Config.BLOCKER_BACKOFF_TIMEOUT_S) {
                    gateFault = "BACK-OFF: indexer did not move back - jammed / encoder?";
                    enter(Gate.FAULT, t);
                    o.rumbleMs = Math.max(o.rumbleMs, 800);
                }
                break;
            case OPENING:
                if (hardClose) {
                    enter(Gate.CLOSING, t);
                } else if (t - gateT >= LR1Config.BLOCKER_DWELL_S) {
                    enter(Gate.OPEN, t);
                    packed = false;                         // a stack packed in storage may move now
                    idxStallSince = Double.NaN;
                    o.rumbleMs = Math.max(o.rumbleMs, 100);   // "shoot now"
                }
                break;
            case OPEN:
                if (hardClose || (!feedOk && t - pausedSince >= pauseGraceS)) {
                    enter(Gate.CLOSING, t);
                }
                break;
            case CLOSING:
                if (t - lastMoveT >= closeStillS) {
                    enter(Gate.CLOSED, t);
                    closedT = t;
                }
                break;
            default:
                break;
        }
        o.blockerRetract = gate == Gate.OPENING || gate == Gate.OPEN || gate == Gate.CLOSING;
        o.kicker = gate == Gate.OPEN && feedOk && in.hasKicker ? LR1Config.KICKER_FEED_POWER : 0;

        // ---------- indexer (manual; the gate owns it while backing off / opening / closing) ----------
        boolean idxOk = in.hasIndexer && in.indexerFault == null;
        if (!rb) {
            packed = false;
        }
        double idx = 0;
        if (gate == Gate.BACK_OFF) {
            idx = -LR1Config.INDEXER_BACKOFF_POWER;
        } else if (gate == Gate.CLOSED || gate == Gate.FAULT || gate == Gate.OPEN) {
            if (rb && !lb) {
                // open: only while the kicker takes them; just closed: not before the blocker is down
                boolean feeding = gate == Gate.OPEN ? o.kicker != 0 : t - closedT >= closeStillS;
                // packed: rest packRestS, then try again (a new ball may wait at the nip)
                boolean resting = packed && t - packedT < cfg.packRestS;
                idx = loadRange && feeding && !resting
                        ? (gate == Gate.OPEN ? cfg.feedIndexerPower : cfg.indexerLoadPower) : 0;
            } else if (lb && !rb) {
                idx = -cfg.indexerLoadPower;
            }
        }
        if (!idxOk) {
            idx = 0;
        }
        // packed stack: the indexer stops itself before MotorGuard's stall rule (0.3 s) latches a JAM
        if (idx > 0 && gate != Gate.BACK_OFF) {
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
                idx = 0;
            }
        }
        if (idx <= 0) {
            idxRunSince = Double.NaN;
            idxStallSince = Double.NaN;
        }
        o.indexer = idx;

        // ---------- rollers (manual) ----------
        boolean rollersOk = in.hasRollers && in.rollerFault == null;
        o.rollers = !rollersOk || (rt && lt) ? 0 : rt ? rollerInPower : lt ? cfg.ejectRollerPower : 0;

        // ---------- scoop: one press toggles, also while driving (not while the blocker is open / feeding) ----------
        if (in.hasScoop) {
            o.scoop = scoop.update(t, live && pressed(in.a, last.a), 0, gate != Gate.CLOSED && gate != Gate.FAULT,
                    true, false);
        }

        // ---------- current reads (each is a hub command) ----------
        boolean slowZone = Double.isFinite(in.turretDeg) && TurretMath.inSlowZone(in.turretDeg);
        o.readTurretAmps = slowZone || o.turretPower != 0 || loop % Math.max(1, cfg.turretAmpsEvery) == 0;
        o.readIndexerAmps = o.indexer != 0;
        o.readRollerAmps = o.rollers != 0;

        lastKicker = o.kicker;
        lastIndexer = o.indexer;
        warnings(in, o, healthy, t, rb, rt, loadRange);
        last = copyButtons(in);
        return o;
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
                          boolean rt, boolean loadRange) {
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
            } else if (healthy && !solver.distanceOk) {
                w.add(String.format(Locale.US, "DISTANCE %.0f in outside the shot table (%.0f..%.0f)",
                        solver.distanceIn, table.minDistance(), table.maxDistance()));
            }
            if (interlock != null) {
                w.add(interlock);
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
        if (note != null && t - noteT < 2.0) {
            w.add(note);
        }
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
        l.add(String.format(Locale.US, "AIM %s  blocker %s  %s", aimMode ? "ON (B = off)" : "off (X = on)", gate,
                aimed ? "AIMED" : "not aimed"));
        l.add(String.format(Locale.US, "Pose %.1f, %.1f in  %.0f deg  %s", in.poseX, in.poseY,
                Math.toDegrees(in.heading), in.poseHealthy ? "OK" : "UNHEALTHY"));
        l.add(String.format(Locale.US, "%s CELL  dist %.0f in  turret %.0f -> %.0f deg", cell, solver.realDistanceIn,
                in.turretDeg, turretTargetDeg));
        l.add(String.format(Locale.US, "Flywheel %.0f / %.0f RPM  %s", in.shooterRpm, shooterRpmCmd,
                in.shooterReady ? "READY" : "-"));
        l.add("Drive " + (out.fieldCentric ? "FIELD" : "ROBOT") + (slow ? " SLOW" : "") + "   scoop " + scoop.state()
                + (driveOffsetRad != 0 ? String.format(Locale.US, "   fwd offset %.0f deg",
                Math.toDegrees(driveOffsetRad)) : ""));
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

    /** the target CELL (no button in this map: the AUDIENCE CELL is up at the start) */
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
        return new Object[]{gate, -1, aimMode ? "aim" : "-", 0, 0, 0, interlock == null ? "" : interlock};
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
                "A scoop   Y clear faults",
                "L3 slow   R3 fwd = robot front",
                "BACK field/robot   START hold 1.5 s: POSE"
        };
    }
}
