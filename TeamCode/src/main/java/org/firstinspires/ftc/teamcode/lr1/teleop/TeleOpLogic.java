package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.AimGate;
import org.firstinspires.ftc.teamcode.lr1.logic.G407Counter;
import org.firstinspires.ftc.teamcode.lr1.logic.HoldToConfirm;
import org.firstinspires.ftc.teamcode.lr1.logic.ShootInterlock;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretFaultClear;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretGuard;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Every decision of the LR1 competition TeleOp, as pure Java: {@link Inputs} (gamepad 1 + sensors) in,
 * {@link Outputs} (motor / servo commands + one-shot requests) out, once per loop. The OpMode only copies hardware
 * values in and commands out (kicker + indexer BEFORE the blocker). Unit tested, incl. a simulated match.
 *
 * <pre>
 * Gamepad 1 (one driver)              does
 * left stick                          drive (FIELD-centric; robot-centric when the pose is unhealthy or BACK)
 * right stick X                       turn
 * RB (hold)                           slow drive
 * RT (hold)                           SHOOT: spin up to the table RPM, feed only when ready + aimed; release = stop
 * LT (hold)                           INTAKE (G407: max 4, rollers reverse at 4, pack checks)
 * LB (hold)                           EJECT: rollers out
 * A                                   pre-spin on / off (default OFF)
 * B                                   clear faults (not while shooting / intaking; at most every 2 s); a turret
 *                                     CURRENT fault only with a trusted zero, max 2x per run (ENCODER / LIMIT /
 *                                     JUMP: pit re-zero); in turret re-zero mode: leave it without zeroing
 * X                                   target CELL: AUDIENCE / REAR (after a TIP) - rumbles, stops a volley
 * Y Y (double press)                  scoop deploy / stow (robot slow, no grip, not shooting; deploy with 0 held)
 * D-pad up / down                     held count +1 / -1 (fix the G407 count)
 * D-pad left / right                  aim trim -1 / +1 deg
 * BACK                                field-centric / robot-centric
 * L3 (hold 0.5 s)                     driver "forward" = where the robot FRONT points now (drive only; the pose
 *                                     is not touched)
 * L3 + R3 (hold 1.5 s, robot still)   RESET POSE: the robot is on the start mark
 * START (tap)                         turret re-zero mode: turret limp, turn it BY HAND onto the mark (pit only),
 *                                     then HOLD Y 1.5 s with the turret still = zero; START tap / B = leave
 * </pre>
 * Every button that is already held when the TeleOp starts must be released first. While START is held, nothing
 * else reacts (START + A / B are the Driver Station's gamepad-assignment chords).
 */
public class TeleOpLogic implements TeleOpBrain {
    /** one loop of inputs; NaN = not available */
    public static class Inputs {
        public double t;
        // gamepad 1
        public double lx, ly, rx, lt, rt;
        public boolean a, b, x, y, lb, rb, up, down, left, right, back, start, l3, r3;
        // localizer
        public double poseX = Double.NaN, poseY = Double.NaN, heading = Double.NaN, vx = Double.NaN, vy = Double.NaN;
        public boolean poseHealthy;
        // devices present
        public boolean hasTurret, hasShooter, hasIndexer, hasRollers, hasKicker, hasBlocker, hasScoop;
        // turret
        public boolean turretZeroed;
        public double turretDeg = Double.NaN, turretVelDegS = Double.NaN;
        public String turretFault;                  // null = ok
        /** the latched guard fault (NONE = ok) and whether the zero is still trusted (zeroed + TurretZeroMemory valid) */
        public TurretGuard.Fault turretFaultKind = TurretGuard.Fault.NONE;
        public boolean turretZeroTrusted;
        // shooter
        public double shooterRpm = Double.NaN;
        /** the target the Shooter's ready gate ran on (last loop) */
        public double shooterTargetRpm = 0;
        public boolean shooterReady;
        public String shooterFault;
        /** short shooter fault diagnosis (ShooterGuard.Diagnosis label, e.g. "NO CURRENT = POWER CABLE ..."); null = none */
        public String shooterDiag;
        /** why a Y would NOT re-arm the latched shooter fault now (Shooter.rearmRefusal; null = it would) */
        public String shooterRearmNo;
        // indexer / rollers
        public double idxTicks = Double.NaN, idxVel = Double.NaN, idxAmps = Double.NaN, idxSent;
        /** when idxTicks / idxVel were really acquired (same clock as t; NaN = at t) - MANUAL's still / stale checks */
        public double idxT = Double.NaN;
        /** false = this loop's hub bulk read failed (SDK zero-filled placeholder, BulkData.isFake) - see bulkReadFailed */
        public boolean idxValid = true;

        /**
         * Review 10 Dec: a failed bulk read gives a zero-filled placeholder - its encoder / speed values are NOT
         * readings: not still, not spun down, no travel.
         */
        public void bulkReadFailed() {
            indexerReadFailed();
            shooterReadFailed();
        }

        /** the indexer's hub read failed: its ticks / velocity are no readings (not still, no travel) */
        public void indexerReadFailed() {
            idxValid = false;
            idxTicks = Double.NaN;
            idxVel = Double.NaN;
        }

        /** the shooter's hub read failed: its RPM is no reading (never "spun down") */
        public void shooterReadFailed() {
            shooterRpm = Double.NaN;
        }
        public String indexerFault, rollerFault;
        public double rollerAmps = Double.NaN, rollerVel = Double.NaN;
        /** the roller power really sent last loop (after its MotorGuard: 0 while OFF / retrying); NaN = unknown */
        public double rollerApplied = Double.NaN;
        /** the roller power in effect when rollerAmps was sampled (NaN = unknown: use rollerApplied) */
        public double rollerAmpsPower = Double.NaN;
        /** the roller speed read together with rollerAmps (same moment, same power); NaN = unknown */
        public double rollerSampleVel = Double.NaN;
        /**
         * rounds 21 / 22: with rollerAmps - the COMMANDED power then (before the guard's taper), the time it was READ
         * and the time its output segment started (command change / guard retry), both on the I/O clock (only their
         * difference is used); NaN = unknown: the loop time / the applied power are used
         */
        public double rollerAmpsCmd = Double.NaN, rollerAmpsT = Double.NaN, rollerAmpsSegT0 = Double.NaN;
        /** the roller MotorGuard tapered because of rollerAmps (paired with that reading) */
        public boolean rollerTaper;
    }

    /** one loop of commands */
    public static class Outputs {
        public final double[] drive = new double[4];  // {FL, FR, BL, BR}
        public double turretPower;
        /** turret re-zero mode: power 0 and FLOAT so it can be turned by hand (no powered motion at all) */
        public boolean turretLimp;
        public double shooterRpm;
        public double kicker, indexer, rollers;
        public boolean blockerRetract;
        public ScoopControl.Cmd scoop = ScoopControl.Cmd.NONE;
        public boolean readTurretAmps, readIndexerAmps, readRollerAmps;
        // one-shot requests (true for one loop)
        public boolean zeroTurret, resetPoseToStart, clearFaults;
        /** Y only: the OpMode re-arms a latched shooter fault (Shooter.resetFault - bounded); B never does */
        public boolean rearmShooter;
        /** v17 blocker only: forward indexer current cap for this write (A, ProtectedMotor.fwdCap); NaN = none */
        public double indexerCapA = Double.NaN;
        /** B cleared a turret CURRENT fault (TurretFaultClear rules): reset the turret guard */
        public boolean clearTurretFault;
        /** rumble this many ms now (0 = none) */
        public int rumbleMs;
        public boolean fieldCentric;
        public final List<String> warnings = new ArrayList<>();
    }

    public final TeleOpConfig cfg;
    public final FieldConstants.Alliance alliance;
    public final ShotTable table;
    public final ShotSolver solver = new ShotSolver();
    public final ShootControl shoot;
    public final IntakeControl intake;
    public final ScoopControl scoop;
    public final AimGate aimGate = new AimGate();
    private final RateEstimator yaw = new RateEstimator(0.05, true);
    private final Outputs out = new Outputs();
    private final HoldToConfirm headingHold, poseHold, zeroHold;
    private Inputs last = null;

    private FieldConstants.Cell cell = FieldConstants.Cell.AUDIENCE;
    private boolean prespin, forceRobotCentric = false, turretLimp = false, aimed = false, wasInRange = true;
    private boolean wasHealthy = true, startChord = false, loadClamped = false, rtArmed = false, ltArmed = false;
    private double sticksIdleSince = Double.NaN;
    private double trimDeg = 0, startDownT = Double.NaN, driveOffsetRad = 0, cellChangedT = -1e9;
    private double rumbleAgainT = -1e9, shooterRpmCmd = 0, turretTargetDeg = Double.NaN, lastClearT = -1e9;
    private String interlock, shotProblem;
    /** B on turret faults (review 4 #2) and the last refused turret clear / re-zero, shown for a while */
    public final TurretFaultClear turretClear = new TurretFaultClear();
    private String turretClearNote = null, rezeroRefused = null;
    private double turretClearNoteT = -1e9;
    private int loop = 0;

    public TeleOpLogic(FieldConstants.Alliance alliance, TeleOpConfig cfg, ShotTable table) {
        this.alliance = alliance;
        this.cfg = cfg;
        this.table = table;
        this.shoot = new ShootControl(cfg);
        this.intake = new IntakeControl(cfg);
        this.scoop = new ScoopControl(cfg);
        this.prespin = cfg.prespinDefault;
        this.headingHold = new HoldToConfirm(cfg.holdHeadingS);
        this.poseHold = new HoldToConfirm(cfg.holdPoseS);
        this.zeroHold = new HoldToConfirm(cfg.holdZeroS);
    }

    public Outputs update(Inputs in) {
        Outputs o = out;
        o.warnings.clear();
        o.rumbleMs = 0;
        o.zeroTurret = o.resetPoseToStart = o.clearFaults = o.clearTurretFault = o.rearmShooter = false;
        o.scoop = ScoopControl.Cmd.NONE;
        double t = in.t;
        loop++;
        if (last == null) {
            last = copyButtons(in);                        // held from INIT: no edge until released
            rtArmed = !(in.rt > 0.3);                      // review 2 #5: a trigger held into START needs a release
            ltArmed = !(in.lt > 0.3);
        }
        if (in.rt <= 0.3) {
            rtArmed = true;
        }
        if (in.lt <= 0.3) {
            ltArmed = true;
        }

        boolean trigger = rtArmed && (in.rt > 0.5 || (shoot.active() && in.rt > 0.3));   // hysteresis on a half press
        boolean wantIntake = ltArmed && in.lt > 0.5;
        boolean healthy = in.poseHealthy && ShotSolver.finite(in.poseX, in.poseY, in.heading);
        double vx = Double.isFinite(in.vx) ? in.vx : Double.NaN, vy = Double.isFinite(in.vy) ? in.vy : Double.NaN;
        double yawRate = healthy ? yaw.update(t, in.heading) : 0;
        if (!healthy) {
            yaw.reset();
        }
        boolean sticksIdle = DriveMath.deadband(in.lx, cfg.stickDeadband) == 0
                && DriveMath.deadband(in.ly, cfg.stickDeadband) == 0
                && DriveMath.deadband(in.rx, cfg.stickDeadband) == 0;
        if (!sticksIdle) {
            sticksIdleSince = Double.NaN;
        } else if (Double.isNaN(sticksIdleSince)) {
            sticksIdleSince = t;
        }
        // "robot still": the measured velocity whenever there is one (also with an unhealthy pose - review 2 #9);
        // without any velocity, the drive must have been zero for cfg.idleNoVelocityS
        boolean velKnown = Double.isFinite(vx) && Double.isFinite(vy);
        boolean robotSlow = sticksIdle && (velKnown
                ? Math.hypot(vx, vy) <= cfg.stillSpeedInPerS
                        && (!healthy || Math.abs(Math.toDegrees(yawRate)) <= cfg.stillYawDegS)
                : t - sticksIdleSince >= cfg.idleNoVelocityS);

        // ---------- START: a TAP (no other button during it) toggles turret re-zero mode ----------
        boolean otherButton = in.a || in.b || in.x || in.y || in.lb || in.rb || in.up || in.down || in.left
                || in.right || in.back || in.l3 || in.r3 || in.lt > 0.5 || in.rt > 0.5;
        if (in.start && !last.start) {
            startDownT = t;
            startChord = otherButton;
        } else if (in.start) {
            startChord |= otherButton;
        } else if (last.start && !Double.isNaN(startDownT)) {
            if (!startChord && t - startDownT <= 1.0 && in.hasTurret && !shoot.active()) {
                turretLimp = !turretLimp;
                aimGate.reset();
            }
            startDownT = Double.NaN;
        }
        boolean live = !in.start;                          // while START is held nothing else reacts

        // ---------- buttons (edges) ----------
        if (live && pressed(in.a, last.a)) {
            prespin = !prespin;
        }
        if (live && pressed(in.x, last.x)) {
            cell = cell == FieldConstants.Cell.AUDIENCE ? FieldConstants.Cell.REAR : FieldConstants.Cell.AUDIENCE;
            aimGate.reset();
            shoot.disarm();                                // a new target needs a fresh trigger press
            cellChangedT = t;
            o.rumbleMs = Math.max(o.rumbleMs, 150);
        }
        if (live && pressed(in.back, last.back)) {
            forceRobotCentric = !forceRobotCentric;
        }
        if (live && pressed(in.left, last.left)) {
            trimDeg = Math.max(-cfg.trimMaxDeg, trimDeg - cfg.trimStepDeg);
        }
        if (live && pressed(in.right, last.right)) {
            trimDeg = Math.min(cfg.trimMaxDeg, trimDeg + cfg.trimStepDeg);
        }
        if (live && pressed(in.up, last.up)) {
            intake.setHeld(intake.g407.held() + 1);
        }
        if (live && pressed(in.down, last.down)) {
            intake.setHeld(intake.g407.held() - 1);
        }

        // ---------- L3: driver forward offset (drive only); L3 + R3 1.5 s, robot still: pose = start mark ----------
        boolean both = live && in.l3 && in.r3;
        if (headingHold.update(t, live && in.l3 && !in.r3, healthy)) {
            driveOffsetRad = in.heading - FieldConstants.driverForwardRad(alliance);
            o.rumbleMs = Math.max(o.rumbleMs, 200);
        }
        if (poseHold.update(t, both, robotSlow)) {
            o.resetPoseToStart = true;
            driveOffsetRad = 0;
            yaw.reset();
            aimGate.reset();
            o.rumbleMs = Math.max(o.rumbleMs, 300);
        }

        // ---------- turret re-zero mode: hold Y 1.5 s, turret still, plausible ----------
        boolean turretStill = Double.isFinite(in.turretVelDegS) && Math.abs(in.turretVelDegS) <= cfg.zeroStillDegS;
        // with an old zero the correction must be small (a hand-turned turret on the mark is near 180 already) - unless
        // the guard says the encoder / zero is untrusted (JUMP: counts lost; LIMIT: wrong zero), then the old angle
        // means nothing (review 4 #2)
        boolean encoderUntrusted = in.turretFaultKind == TurretGuard.Fault.JUMP
                || in.turretFaultKind == TurretGuard.Fault.LIMIT
                || in.turretFaultKind == TurretGuard.Fault.ENCODER;   // round 2 N1: moved without counting
        boolean plausible = !in.turretZeroed || !Double.isFinite(in.turretDeg) || encoderUntrusted
                || Math.abs(in.turretDeg - TurretMath.MARK_DEG) <= cfg.rezeroMaxCorrectionDeg;
        rezeroRefused = null;
        if (turretLimp) {
            if (live && in.y && !(turretStill && plausible)) {
                rezeroRefused = !turretStill
                        ? (Double.isFinite(in.turretVelDegS)
                        ? String.format(Locale.US, "turret moving %.0f deg/s - hold it still", in.turretVelDegS)
                        : "turret speed unknown")
                        : String.format(Locale.US, "the old zero says %.0f deg, more than %.0f from the mark (180) - "
                        + "is it ON the mark?", in.turretDeg, cfg.rezeroMaxCorrectionDeg);
            }
            if (zeroHold.update(t, live && in.y, turretStill && plausible)) {
                o.zeroTurret = true;
                turretLimp = false;
                aimGate.reset();
                o.rumbleMs = Math.max(o.rumbleMs, 400);
            }
            if (live && pressed(in.b, last.b)) {
                turretLimp = false;                        // keep the old zero
            }
        } else {
            zeroHold.update(t, false, false);
            // B: clear faults - not while shooting / intaking (a stall would be re-commanded at once), max every 2 s
            if (live && pressed(in.b, last.b) && !trigger && !shoot.active() && !wantIntake && !in.lb
                    && t - lastClearT >= cfg.clearFaultsEveryS) {
                shoot.resetFault();
                o.clearFaults = true;                      // the OpMode resets shooter / indexer / roller guards
                o.rearmShooter = true;
                lastClearT = t;
                if (in.turretFaultKind != TurretGuard.Fault.NONE) {
                    String no = turretClear.refusal(in.turretFaultKind, in.turretZeroTrusted);
                    if (no == null) {
                        turretClear.use();
                        o.clearTurretFault = true;
                        turretClearNote = "TURRET CURRENT cleared (" + turretClear.remaining() + " B clears left)";
                    } else {
                        turretClearNote = "B: " + no;
                        o.rumbleMs = Math.max(o.rumbleMs, 300);
                    }
                    turretClearNoteT = t;
                }
            }
        }

        // ---------- localization ----------
        if (wasHealthy != healthy) {
            shoot.disarm();                                // pose health changed: re-arm with a fresh press
            if (!healthy) {
                o.rumbleMs = Math.max(o.rumbleMs, 500);
            }
        }
        wasHealthy = healthy;
        if (healthy) {
            solver.solve(in.poseX, in.poseY, in.heading, vx, vy, yawRate, FieldConstants.cell(alliance, cell), table,
                    cfg, trimDeg);
        } else {
            solver.solve(Double.NaN, Double.NaN, Double.NaN, 0, 0, 0, null, table, cfg, trimDeg);
        }
        boolean manual = !healthy && cfg.manualFallbackEnabled;

        // ---------- drive ----------
        o.fieldCentric = healthy && !forceRobotCentric;
        double[] d = DriveMath.drive(in.lx, in.ly, in.rx, o.fieldCentric, in.heading - driveOffsetRad,
                FieldConstants.driverForwardRad(alliance), in.rb, cfg);
        int held = intake.g407.held();
        boolean singleCap = wantIntake && held >= 2 && held < G407Counter.MAX_HELD;
        for (int i = 0; i < 4; i++) {
            // G407 SINGLE (held 2-3) while intaking: the planned 0.3 m/s cap (as a power scale)
            o.drive[i] = singleCap ? d[i] * cfg.singleModeDriveScale : d[i];
        }

        // ---------- interlocks ----------
        interlock = ShootInterlock.reason(in.hasBlocker, in.hasKicker, in.hasIndexer, in.hasShooter, in.hasTurret,
                in.turretZeroed, in.turretFault, in.shooterFault, in.indexerFault);
        if (interlock == null && turretLimp) {
            interlock = "NO SHOOTING: turret re-zero mode (START)";
        }
        if (interlock == null && !healthy && !manual) {
            interlock = "NO SHOOTING: pose unhealthy / not set";
        }
        if (interlock == null && scoop.moving()) {
            interlock = "NO SHOOTING: scoop moving";
        }
        boolean interlockOk = interlock == null;

        // ---------- turret aim (never powered before a valid zero, never in re-zero mode) ----------
        boolean turretOk = in.turretZeroed && Double.isFinite(in.turretDeg) && in.turretFault == null && !turretLimp;
        boolean inLoadRange = turretOk && TurretMath.inLoadRange(in.turretDeg);
        boolean loadWanted = !shoot.active() && !trigger && intake.wantsLoadRange(wantIntake);
        double wantedDeg;      // unwrapped wish (for the aim gate: a CELL in the dead zone is never aimed)
        double ff = 0;
        if (healthy) {
            wantedDeg = solver.turretWantedDeg;
            turretTargetDeg = solver.turretLegalDeg;
            if (solver.turretInRange) {
                ff = cfg.turretKv * solver.turretRateDegS;
            } else if (Double.isFinite(in.turretDeg)) {
                // target in the dead zone around forward: wait at the soft limit on the turret's own side (a wish
                // near 0 / 360 must not flip the target between 10 and 350 from loop to loop)
                turretTargetDeg = in.turretDeg <= TurretMath.MARK_DEG ? TurretMath.MIN_DEG : TurretMath.MAX_DEG;
            }
        } else if (manual) {
            wantedDeg = TurretMath.MARK_DEG;
            turretTargetDeg = TurretMath.MARK_DEG;
        } else {
            wantedDeg = Double.NaN;
            turretTargetDeg = Double.NaN;
        }
        loadClamped = false;
        if (loadWanted && Double.isFinite(turretTargetDeg)) {
            double lo = LR1Config.TURRET_LOAD_MIN_DEG + cfg.loadRangeMarginDeg;
            double hi = LR1Config.TURRET_LOAD_MAX_DEG - cfg.loadRangeMarginDeg;
            double c = Math.max(lo, Math.min(hi, turretTargetDeg));
            if (c != turretTargetDeg) {
                turretTargetDeg = c;
                ff = 0;
                loadClamped = true;
            }
        }
        o.turretLimp = turretLimp;
        if (!turretOk || !Double.isFinite(turretTargetDeg)) {
            o.turretPower = 0;
        } else {
            o.turretPower = TurretMath.seekPower(in.turretDeg, turretTargetDeg, cfg.turretKp) + ff;
        }
        if (!Double.isFinite(o.turretPower)) {
            o.turretPower = 0;
        }
        aimed = turretOk && Double.isFinite(wantedDeg)
                && aimGate.update(t, in.turretDeg, in.turretDeg + TurretMath.wrap180(wantedDeg - in.turretDeg));
        if (!turretOk || !Double.isFinite(wantedDeg)) {
            aimGate.reset();
        }
        boolean inRange = !healthy || solver.turretInRange;
        if (wasInRange && !inRange) {
            o.rumbleMs = Math.max(o.rumbleMs, 300);
        }
        if (!inRange && trigger && t >= rumbleAgainT) {
            o.rumbleMs = Math.max(o.rumbleMs, 200);
            rumbleAgainT = t + 1.0;
        }
        wasInRange = inRange;

        // ---------- shot gates ----------
        boolean geometryOk = healthy ? solver.geometryOk() : manual;
        shotProblem = !healthy ? (manual ? "MANUAL AIM: pose lost - turret straight back, aim with the robot" : "NO POSE")
                : solver.geometryProblem();
        boolean aimOk = aimed && geometryOk;

        // ---------- flywheel ----------
        double wantRpm = healthy ? solver.rpm : manual ? cfg.manualRpm : 0;
        if (!Double.isFinite(wantRpm) || wantRpm < 0) {
            wantRpm = 0;
        }
        boolean spin = (trigger || shoot.active() || prespin) && in.shooterFault == null && in.hasShooter;
        double target = spin ? wantRpm : 0;
        // hysteresis: a new target resets the ready gate, so small distance changes must not move it
        if (target == 0 || shooterRpmCmd == 0 || Math.abs(target - shooterRpmCmd) >= cfg.rpmUpdateStep) {
            shooterRpmCmd = Math.min(LR1Config.SHOOTER_MAX_RPM, target);
        }
        o.shooterRpm = shooterRpmCmd;

        // ---------- shoot sequence (owns kicker, blocker and - while active - the indexer) ----------
        // readiness only counts for the target commanded NOW (Shooter's gate ran on last loop's target), finite RPM
        boolean readyNow = in.shooterReady && in.shooterFault == null && Double.isFinite(in.shooterRpm)
                && shooterRpmCmd > 0 && Math.abs(in.shooterTargetRpm - shooterRpmCmd) < 0.5;
        shoot.update(t, trigger && live, interlockOk, readyNow, aimOk, in.shooterRpm, shooterRpmCmd, in.idxTicks,
                in.idxVel, inLoadRange, intake.g407);
        if (shoot.takeFaultEvent()) {
            o.rumbleMs = Math.max(o.rumbleMs, 800);
        }

        // ---------- intake (G407 owner; owns the indexer while not shooting) ----------
        boolean indexerFree = !shoot.active() && !trigger && in.indexerFault == null && in.hasIndexer;
        boolean rollersOk = in.hasRollers && in.rollerFault == null;
        intake.update(t, wantIntake && rollersOk && live, in.lb && rollersOk && live, indexerFree, inLoadRange,
                in.idxTicks, in.idxVel, in.idxAmps, in.idxSent, in.rollerAmps, in.rollerVel);
        if (intake.g407.takeFullEvent()) {
            o.rumbleMs = Math.max(o.rumbleMs, 400);
        }
        if (intake.g407.takeDisagreeEvent()) {
            o.rumbleMs = Math.max(o.rumbleMs, 250);
        }

        o.kicker = shoot.kickerPower();
        o.indexer = shoot.active() ? shoot.indexerPower() : intake.indexerPower();
        o.rollers = rollersOk ? intake.rollerPower() : 0;
        o.blockerRetract = shoot.retract();

        // ---------- scoop (robot slow, no grip, not shooting) ----------
        if (in.hasScoop) {
            o.scoop = scoop.update(t, live && !turretLimp && pressed(in.y, last.y), intake.g407.held(),
                    shoot.active() || trigger, robotSlow, intake.gripActive(t));
        }

        // ---------- current reads for the next loop (each one is a hub command) ----------
        boolean slowZone = Double.isFinite(in.turretDeg) && TurretMath.inSlowZone(in.turretDeg);
        o.readTurretAmps = slowZone || o.turretPower != 0 || loop % Math.max(1, cfg.turretAmpsEvery) == 0;
        o.readIndexerAmps = intake.wantsIndexerAmps() || o.indexer != 0;
        o.readRollerAmps = intake.wantsRollerAmps() || o.rollers != 0;

        warnings(in, o, healthy, t);
        last = copyButtons(in);
        return o;
    }

    private void warnings(Inputs in, Outputs o, boolean healthy, double t) {
        List<String> w = o.warnings;
        if (t - cellChangedT < 2.0) {
            w.add("TARGET NOW: " + cell + " CELL (press RT again)");
        }
        if (!healthy) {
            w.add(cfg.manualFallbackEnabled
                    ? "POSE UNHEALTHY: robot-centric, MANUAL AIM (turret straight back)"
                    : "POSE UNHEALTHY / NOT SET: robot-centric, no auto-aim, no shooting");
        }
        if (turretLimp) {
            w.add("TURRET RE-ZERO: turn it BY HAND onto the mark, then HOLD Y 1.5 s (turret still); START / B = cancel");
        } else if (in.hasTurret && !in.turretZeroed) {
            w.add("TURRET NOT ZEROED: it does not move (pit: START, turn onto the mark, hold Y)");
        }
        if (healthy && !solver.turretInRange) {
            w.add(String.format(Locale.US, "TARGET OUT OF TURRET RANGE: wants %.0f deg (10..350) - turn the robot",
                    solver.turretWantedDeg));
        }
        if (loadClamped) {
            w.add("INTAKE: turret held in the LOAD RANGE - NOT on the HIVE");
        }
        if (interlock != null) {
            w.add(interlock);
        }
        if (in.turretFault != null) {
            String no = turretClear.refusal(in.turretFaultKind, in.turretZeroTrusted);
            w.add(in.turretFault + (no == null ? " (B clears, " + turretClear.remaining() + " left)" : " - " + no));
        }
        if (turretClearNote != null && t - turretClearNoteT < 3.0) {
            w.add(turretClearNote);
        }
        if (rezeroRefused != null) {
            w.add("RE-ZERO REFUSED: " + rezeroRefused);
        }
        if (in.shooterFault != null) {
            w.add(in.shooterFault + " (B clears)");
        }
        if (in.indexerFault != null) {
            w.add(in.indexerFault + " (B clears, intake + shoot released)");
        }
        if (in.rollerFault != null) {
            w.add(in.rollerFault + " (B clears, intake released)");
        }
        if (!shoot.seq.fault().isEmpty()) {
            w.add("BLOCKER: " + shoot.seq.fault() + " (B clears)");
        }
        if (!scoop.refused().isEmpty()) {
            w.add(scoop.refused());
        }
        if (intake.g407.packCheckWanted() && intake.run() != IntakeControl.Run.RUNNING) {
            w.add("G407: " + intake.status());
        }
        if (forceRobotCentric) {
            w.add("ROBOT-CENTRIC (BACK)");
        }
        if (in.rt > 0.5 && !shoot.active() && intake.g407.held() == 0) {
            w.add("0 BALLS COUNTED: nothing to shoot (D-pad up if the count is wrong)");
        }
        boolean turretOk = in.turretZeroed && Double.isFinite(in.turretDeg) && !turretLimp;
        if (in.rt > 0.5 && !shoot.active() && turretOk && !TurretMath.inLoadRange(in.turretDeg)) {
            w.add("TURRET OUTSIDE THE LOAD RANGE (90..270): no volley - turn the robot");
        }
    }

    /** telemetry lines (the OpMode prints them every few loops) */
    public List<String> describe(Inputs in) {
        List<String> l = new ArrayList<>();
        l.add(String.format(Locale.US, "Pose %.1f, %.1f in  %.1f deg  %s  v %.0f in/s  yaw %.0f deg/s",
                in.poseX, in.poseY, Math.toDegrees(in.heading), in.poseHealthy ? "OK" : "UNHEALTHY",
                solver.speedInPerS, solver.yawRateDegS));
        l.add(String.format(Locale.US, "Target %s CELL  dist %.1f in (table %.1f, tof %.2f s)  off-axis %.0f deg",
                cell, solver.realDistanceIn, solver.distanceIn, solver.tofS, solver.offAxisDeg));
        l.add(String.format(Locale.US, "Shooter %.0f / %.0f RPM  ready %s  prespin %s", in.shooterRpm, shooterRpmCmd,
                in.shooterReady, prespin ? "ON" : "off"));
        l.add(String.format(Locale.US, "Turret %.1f -> %.1f deg (wants %.1f)  trim %+.0f  aimed %s  B clears %d",
                in.turretDeg, turretTargetDeg, solver.turretWantedDeg, trimDeg, aimed, turretClear.remaining()));
        l.add(String.format(Locale.US, "Balls held %d  (pack %d, in %d edges, out %d)  %s", intake.g407.held(),
                intake.lastReading(), intake.g407.edges(), intake.g407.shots(), intake.status()));
        l.add("Shoot " + shoot.status() + "  ready " + in.shooterReady + "  aim " + aimed
                + (shotProblem == null ? "" : "  gate: " + shotProblem));
        l.add("Scoop " + scoop.state() + "   drive " + (out.fieldCentric ? "FIELD" : "ROBOT") + "-centric"
                + (driveOffsetRad != 0 ? String.format(Locale.US, " (offset %.0f deg)", Math.toDegrees(driveOffsetRad))
                : ""));
        return l;
    }

    private static boolean pressed(boolean now, boolean before) {
        return now && !before;
    }

    private static Inputs copyButtons(Inputs in) {
        Inputs c = new Inputs();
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
    public FieldConstants.Cell cell() {
        return cell;
    }

    public boolean prespin() {
        return prespin;
    }

    public double trimDeg() {
        return trimDeg;
    }

    public boolean aimed() {
        return aimed;
    }

    public boolean turretLimp() {
        return turretLimp;
    }

    /** the OpMode's Turret refused the clear this loop asked for (round 2 N4): no clear is counted */
    public void turretClearFailed() {
        turretClear.refund();
        turretClearNote = "B: TURRET clear failed - pit only (START re-zero)";
    }

    public String interlock() {
        return interlock;
    }

    public String shotProblem() {
        return shotProblem;
    }

    public double turretTargetDeg() {
        return turretTargetDeg;
    }

    public double driveOffsetRad() {
        return driveOffsetRad;
    }

    public int held() {
        return intake.g407.held();
    }

    @Override
    public ShotSolver solver() {
        return solver;
    }

    @Override
    public Object[] logTail() {
        return new Object[]{shoot.seq.state(), held(), intake.status(), intake.g407.shots(), shoot.dip() ? 1 : 0,
                shoot.dipBaselineValid() ? 1 : 0, shotProblem == null ? "" : shotProblem};
    }

    @Override
    public boolean busy() {
        return shoot.active();
    }

    /** gamepad layout for the INIT screen */
    public static String[] gamepadDiagram() {
        return new String[]{
                "      LT intake          RT SHOOT (hold)",
                "      LB eject           RB slow",
                "   BACK field/robot   START tap: turret re-zero (pit)",
                "  [L stick] drive        (Y) YY scoop",
                "   L3 hold: drive fwd  (X) CELL  (B) clear faults",
                "   L3+R3 1.5 s: POSE RESET   (A) pre-spin",
                "  D-pad up/dn held +/-1   left/right aim trim",
                "               [R stick X] turn"
        };
    }
}
