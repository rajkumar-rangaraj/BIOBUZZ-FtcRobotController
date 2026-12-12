package org.firstinspires.ftc.teamcode.lr1.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.localization.LR1Localizer;
import org.firstinspires.ftc.teamcode.lr1.localization.PoseSession;
import org.firstinspires.ftc.teamcode.lr1.logic.HoldToConfirm;
import org.firstinspires.ftc.teamcode.lr1.logic.ShutdownBudget;
import org.firstinspires.ftc.teamcode.lr1.logic.StillWait;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretZeroMemory;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.firstinspires.ftc.teamcode.lr1.subsystems.ProtectedMotor;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Turret;

/**
 * LR1 competition TeleOp (one driver, gamepad 1 or 2 - merged, {@link DriverPad}; layout in {@link DriverMapLogic} and README_LR1.md). This class only
 * moves values between the hardware and the driver map ({@link #USE_DRIVER_MAP}: {@link DriverMapLogic}, else the old
 * {@link TeleOpLogic}; both pure, unit tested):
 * <ul>
 *   <li>loop: clear the bulk cache (MANUAL), update the localizer, read inputs, run the logic, write the outputs in
 *       the safe order: kicker + indexer FIRST, the blocker LAST;</li>
 *   <li>turret through {@link Turret} (no move before the zero, soft limits, slow zone, guard), flywheel through
 *       {@link Shooter} (4000 RPM cap, ShooterGuard), indexer + rollers through {@link ProtectedMotor} (MotorGuard);
 *       currents only when the logic asks (each is a hub command), battery every 10th loop, telemetry every 4th;</li>
 *   <li>{@link LR1Hardware#stopAll()} in finally (also on a crash).</li>
 * </ul>
 * INIT: turret by hand onto the alignment mark + X (zero; 13 Dec: the mark = shooter over the intake = 0). Robot STILL
 * on the start mark (StartPoses.INIT_TEXT: REAR on the audience wall, intake toward the HIVE) + A = Pinpoint IMU
 * calibration + start pose (otherwise the Pinpoint keeps the pose it has, e.g. from AUTO - VERIFY).
 */
public abstract class LR1TeleOpBase extends LinearOpMode {
    /** true = the 5 Dec driver map ({@link DriverMapLogic}); false = the old map ({@link TeleOpLogic}) */
    public static final boolean USE_DRIVER_MAP = true;

    protected abstract FieldConstants.Alliance alliance();

    private LR1Hardware hw;
    private LR1Localizer loc;
    private Turret turret;
    private CsvLog log;
    /** the blocker was commanded RETRACT in the last loop */
    private boolean blockerOpen = false;

    @Override
    public void runOpMode() {
        hw = new LR1Hardware(hardwareMap);
        try {
            runTeleOp();
        } finally {
            shutdown();
        }
    }

    /**
     * End of the OpMode, ONE deadline (SDK 12 gives stop() 900 ms): 0.60 s from entering here. What the SDK already
     * did on a Driver Station STOP (bytecode of RobotCore / Hardware 12.0.0): OpModeManagerImpl.callActiveOpModeStop()
     * blocks "dangerous" hub writes (servo positions, non-zero power), runs the hub FAILSAFE (motors off, servo PWM
     * OFF) and only then interrupts this thread. So after a STOP nothing here can move the blocker: it goes limp
     * wherever it is (BENCH CHECK in README_LR1.md). Order: the log and localizer closes start at once on helper
     * threads (they may block; they never touch the motors / servos); zero powers (synchronous hub I/O - best effort,
     * NOT bounded by the deadline); the feed-still wait + BLOCK only while writes still go out (a crash inside the
     * OpMode) and only with time left; the turret settle READ (zero carry-over) with what is left; then the closes are
     * waited for until the same deadline - a hanging VisionPortal never holds STOP.
     */
    private void shutdown() {
        boolean interrupted = Thread.interrupted();         // the waits below must not be cut short
        ShutdownBudget budget = new ShutdownBudget(StillWait.SYSTEM, 0.60, 0.05);
        try {
            Thread logClose = ShutdownBudget.startDaemon(log == null ? null : log::close, "lr1-log-close");
            Thread locClose = ShutdownBudget.startDaemon(loc == null ? null : loc::close, "lr1-localizer-close");
            boolean canCommand = !LR1Hardware.dangerousWritesBlocked();
            // feed first, every motor off (zero power is never refused), scoop safe; BLOCK at once unless it was open
            hw.stopAll(!blockerOpen);
            if (blockerOpen && canCommand) {
                // BLOCK only once the feed was seen still; out of time = the blocker stays RETRACTED
                interrupted |= hw.blockWhenFeedStill(0.30, budget.grant(0.35, 0.0));
            }
            if (turret != null) {                           // reads only (allowed after STOP): the zero carry-over
                double w = budget.grant(blockerOpen ? 0.10 : 0.30, 0.04);
                if (w > 0) {
                    interrupted |= turret.settleAndRemember(hw::refresh, w);
                }
            }
            budget.awaitAll(logClose, locClose);
        } finally {
            if (interrupted || Thread.interrupted()) {
                Thread.currentThread().interrupt();
            }
        }
    }

    /**
     * Round 20: the pit calibration of the rollers ("LR1 Roller Calibrate (rollers EMPTY)", roller_cal.json in
     * CsvLog.dir() = /storage/emulated/0/lr1 = /sdcard/lr1)
     * into the driver map - the only reference that lets STACK EMPTY clear "balls may be inside". Returns the INIT line
     * (null = old map / no rollers).
     */
    private String loadRollerCalibration(TeleOpBrain logic, TeleOpConfig cfg) {
        if (!(logic instanceof DriverMapLogic) || hw.rollers == null) {
            return null;
        }
        java.io.File f = new java.io.File(CsvLog.dir(), org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration.FILE_NAME);
        try {
            org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration cal =
                    org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration.load(f);
            if (cal == null) {
                return "!! ROLLERS NOT CALIBRATED - run LR1 Roller Calibrate (rollers EMPTY)";
            }
            String why = DriverMapLogic.validateCalibration(cal, cfg);
            if (why != null) {
                return "!! ROLLER CALIBRATION REJECTED (" + why + ") - run LR1 Roller Calibrate";
            }
            ((DriverMapLogic) logic).setRollerCalibration(cal);
            return "Rollers calibrated " + new java.text.SimpleDateFormat("d MMM HH:mm", java.util.Locale.US)
                    .format(new java.util.Date(cal.timestampMs));
        } catch (Exception ex) {
            return "!! ROLLER CALIBRATION UNREADABLE (" + ex.getMessage() + ") - run LR1 Roller Calibrate";
        }
    }

    private final BlockerV17 v17 = new BlockerV17();
    private final BlockerV17.Sense v17In = new BlockerV17.Sense();
    private boolean v17LastY = false;
    private TeleOpBrain v17Brain;

    /** v17: what the blocker supervisor needs this loop */
    private BlockerV17.Sense v17Sense(double t, TeleOpLogic.Inputs in, ProtectedMotor indexer, Shooter shooter,
                                      TeleOpLogic.Outputs out) {
        v17In.t = t;
        v17In.idxTicks = indexer.ticks();
        v17In.idxVel = indexer.vel();
        v17In.idxAmps = indexer.lastAmps();
        v17In.idxAmpsPower = indexer.lastAmpsPower();       // the power the reading was taken under (review G4)
        v17In.rpm = shooter.rpm();
        v17In.targetRpm = out.shooterRpm;
        v17In.switchPresent = hw.blockerSwitchPresent();
        v17In.switchPressed = hw.blockerSwitchPressed();
        v17In.yPressed = in.y && !v17LastY;
        v17LastY = in.y;
        v17In.stackEmpty = v17Brain instanceof DriverMapLogic && !((DriverMapLogic) v17Brain).stackMaybeLoaded();
        DriverMapLogic.Gate g = v17Brain instanceof DriverMapLogic ? ((DriverMapLogic) v17Brain).gate() : null;
        v17In.closing = g == DriverMapLogic.Gate.CLOSING || g == DriverMapLogic.Gate.FAULT_CLOSING;
        v17In.volley = v17Brain instanceof DriverMapLogic && ((DriverMapLogic) v17Brain).volley();
        v17In.rbHeld = in.rb;
        return v17In;
    }

    private void runTeleOp() {
        hw.driveSpeedControl();                                // 4 Dec: equal wheel speeds (robot curved right)
        TeleOpConfig cfg = new TeleOpConfig();
        turret = new Turret(hw.turret);
        Shooter shooter = new Shooter(hw.shooter);
        ProtectedMotor indexer = new ProtectedMotor(LR1Config.INDEXER, hw.indexer);
        indexer.guard.stallPower = LR1Config.INDEXER_STALL_POWER;
        ProtectedMotor rollers = new ProtectedMotor(LR1Config.ROLLERS, hw.rollers);
        rollers.freshen = hw::refresh;                     // round 23: a fresh speed with each roller current read
        loc = LocalizerProvider.create(hw, turret, alliance());
        TeleOpBrain logic = USE_DRIVER_MAP ? new DriverMapLogic(alliance(), cfg, ShotTable.lr1())
                : new TeleOpLogic(alliance(), cfg, ShotTable.lr1());
        TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
        v17Brain = logic;
        String rollerCal = loadRollerCalibration(logic, cfg);
        telemetry.setMsTransmissionInterval(100);

        // INIT holds (review 1 Dec): a button already held when INIT starts must be released first
        HoldToConfirm zeroHold = new HoldToConfirm(1.0), poseHold = new HoldToConfirm(1.0);
        while (opModeInInit()) {
            hw.refresh();
            loc.update();
            double now = getRuntime();
            boolean turretStill = Math.abs(turret.velDegS()) < cfg.zeroStillDegS;
            // X: only when the turret has NO zero in this power cycle (AUTO's zero is carried) and it is still
            if (zeroHold.update(now, gamepad1.x || gamepad2.x, !turret.zeroed() && turretStill)) {
                turret.zeroOnMark(hw::refresh);
                DriverPad.rumble(gamepad1, gamepad2, 300);
            }
            // A: robot STILL (measured speed when there is one) - IMU recalibration, then the start pose (review 4 #4)
            double v = Math.hypot(loc.vxInPerS(), loc.vyInPerS());
            boolean robotStill = !Double.isFinite(v) || v <= cfg.stillSpeedInPerS;
            // 8 Dec bug bash (BB01 F2): never over a HEALTHY pose carried from AUTO (the robot left the start mark)
            String aRefused = PoseSession.initStartMarkRefusal(loc.isHealthy());
            if (poseHold.update(now, (gamepad1.a || gamepad2.a) && aRefused == null, robotStill)) {
                loc.calibrateAtStart();
                PoseSession.markValid("start mark confirmed in TeleOp INIT");
                DriverPad.rumble(gamepad1, gamepad2, 300);
            }
            telemetry.addLine("LR1 TeleOp " + alliance() + "  - one driver, gamepad 1 or 2 (now: "
                    + DriverPad.which(gamepad1, gamepad2) + ")");
            for (String l : USE_DRIVER_MAP ? DriverMapLogic.gamepadDiagram() : TeleOpLogic.gamepadDiagram()) {
                telemetry.addLine(l);
            }
            telemetry.addLine("INIT: HOLD X 1 s = turret ON THE MARK (zero)");
            telemetry.addLine(aRefused == null ? "INIT: HOLD A 1 s = robot STILL on the start mark (pose)"
                    : (gamepad1.a || gamepad2.a ? "!! " : "INIT: ") + aRefused);
            telemetry.addData("Turret", !turret.present() ? "missing" : turret.zeroCarried() ? String.format(
                    java.util.Locale.US, "zero carried from AUTO / earlier OpMode (encoder moved %.1f deg since)",
                    TurretZeroMemory.lastCarryDiffDeg()) : turret.zeroed() ? "zeroed" : "NOT ZEROED - turn onto the mark, HOLD X"
                    + (turretStill ? "" : " (turret moving)"));
            telemetry.addData("Pose", "%.1f, %.1f in  %.0f deg  %s  (%s)", loc.xIn(), loc.yIn(),
                    Math.toDegrees(loc.headingRad()), loc.isHealthy() ? "healthy" : "UNHEALTHY", PoseSession.source());
            if (!PoseSession.valid()) {
                telemetry.addLine("!! POSE NOT SET: robot on the start mark, HOLD A (else robot-centric, no aim; after"
                        + " PLAY: HOLD B 1.5 s)");
            }
            telemetry.addData("Start mark", FieldConstants.start(alliance()).toString());
            telemetry.addLine("Start: " + org.firstinspires.ftc.teamcode.lr1.localization.StartPoses.INIT_TEXT);
            if (!cfg.loadRangeReachable()) {
                telemetry.addLine("!! TURRET LOAD RANGE " + cfg.loadRangeText() + " is outside the turret range "
                        + org.firstinspires.ftc.teamcode.lr1.logic.TurretMath.rangeText()
                        + ": RB store + SHOOT ALL can not feed (coach: LR1Config.TURRET_LOAD_CENTER_DEG)");
            }
            if (rollerCal != null) {
                telemetry.addLine(rollerCal);
            }
            if (LR1Config.BLOCKER_V17) {
                telemetry.addData("Blocker", LR1Config.blockerLine());
            }
            telemetry.addData("Localizer", loc.status());
            telemetry.addData("Not configured", hw.missingText());
            for (String w : hw.warnings) {
                telemetry.addLine("!! " + w);
            }
            telemetry.addData("Battery", "%.2f V", hw.volts());
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }
        // 8 Dec bug bash (BB02 #9, G403): never move the blocker during INIT (AUTO may have left it limp anywhere) -
        // BLOCK is written right after PLAY
        if (hw.blocker != null) {
            hw.blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS);
        }
        logic.blockerClosedAt(0);                          // review: the close settle counts from this BLOCK write
        PoseSession.consumeAutoCarry();                    // the AUTO pose is this TeleOp's now

        log = new CsvLog("teleop", "t", "loopMs", "x", "y", "headingDeg", "healthy", "dist", "virtDist", "turretDeg",
                "turretTarget", "rpm", "targetRpm", "ready", "aimed", "shoot", "held", "intake", "kicker", "indexer",
                "rollers", "shots", "dip", "dipBaseValid", "gate", "shooterAmps", "shooterDiag");
        ElapsedTime clock = new ElapsedTime();
        DcMotorEx[] wheels = {hw.fl, hw.fr, hw.bl, hw.br};
        double volts = hw.volts(), lastLoopT = 0;
        int loop = 0;
        boolean limp = false;
        while (opModeIsActive()) {
            hw.refresh();
            double t = clock.seconds();
            double loopMs = (t - lastLoopT) * 1000;
            lastLoopT = t;
            if (loop++ % cfg.batteryEvery == 0) {
                volts = hw.volts();
            }
            loc.update();

            // ---------- inputs ----------
            in.t = t;
            DriverPad.read(in, gamepad1, gamepad2);         // the driver on gamepad 1 OR 2
            in.poseX = loc.xIn();
            in.poseY = loc.yIn();
            in.heading = loc.headingRad();
            in.vx = loc.vxInPerS();
            in.vy = loc.vyInPerS();
            // a "healthy" pose that was never set in this power cycle is (0, 0, 0): not usable (review 1 Dec #7)
            in.poseHealthy = loc.isHealthy() && PoseSession.valid();
            in.hasTurret = turret.present();
            in.hasShooter = shooter.present();
            in.hasIndexer = indexer.present();
            in.hasRollers = rollers.present();
            in.hasKicker = hw.kicker != null;
            in.hasBlocker = hw.blocker != null;
            in.hasScoop = hw.scoop != null;
            in.turretZeroed = turret.zeroed();
            in.turretDeg = turret.deg();
            in.turretVelDegS = turret.velDegS();
            in.turretFault = turret.guard().faulted() ? turret.guard().reason() : null;
            in.turretFaultKind = turret.guard().fault();
            in.turretZeroTrusted = turret.zeroTrusted();
            in.shooterRpm = shooter.rpm();
            in.shooterTargetRpm = shooter.targetRpm();
            in.shooterReady = shooter.ready();
            in.shooterFault = shooter.faulted() ? shooter.faultReason() : null;
            in.shooterDiag = shooter.faulted() ? shooter.diagnosis().label : null;
            in.shooterRearmNo = shooter.rearmRefusal(t);
            in.idxTicks = indexer.ticks();
            in.idxVel = indexer.vel();
            in.idxAmps = indexer.lastAmps();                 // read in last loop's set() when the logic asked
            in.idxSent = indexer.lastOut();
            in.indexerFault = indexer.jammed() ? "INDEXER JAM: " + indexer.guard.lastReason() : null;
            in.rollerAmps = rollers.lastAmps();
            in.rollerVel = rollers.vel();
            in.rollerApplied = rollers.lastOut();            // after the roller MotorGuard (0 while it retries)
            in.rollerAmpsPower = rollers.lastAmpsPower();    // the power the current above was read under
            in.rollerSampleVel = rollers.lastAmpsVel();      // ... and the speed read with it
        in.rollerAmpsCmd = rollers.lastAmpsCmd();        // ... the commanded power then (before a taper)
        in.rollerAmpsT = rollers.lastAmpsT();            // ... when it was read (I/O clock)
        in.rollerAmpsSegT0 = rollers.lastAmpsSegT0();    // ... and when its output segment started (same clock)
        in.rollerTaper = rollers.lastAmpsTaper();        // ... and whether the guard tapered because of it
            in.rollerFault = rollers.jammed() ? "ROLLER JAM: " + rollers.guard.lastReason() : null;

            TeleOpLogic.Outputs out = logic.update(in);
            if (LR1Config.BLOCKER_V17) {                    // v17 blocker rules on top of the brain (flag off: none)
                v17.apply(v17Sense(t, in, indexer, shooter, out), out);
            }

            // ---------- one-shot requests ----------
            if (out.resetPoseToStart) {
                loc.resetToStart();
                PoseSession.markValid(USE_DRIVER_MAP ? "pose reset on the start mark (B hold)"
                        : "pose reset on the start mark (L3 + R3)");
            }
            if (out.rearmShooter) {
                shooter.resetFault(t);                      // Y only: a latched fault, 3 per run, 5 s after the trip
            }
            if (out.clearFaults) {
                indexer.guard.clearJam();                   // only a latched JAM; a retry pause stays
                rollers.guard.clearJam();
            }
            if (out.clearTurretFault && !turret.clearCurrentFault()) {
                logic.turretClearFailed();                  // round 2 N4: count only a clear that happened
            }
            if (out.zeroTurret) {
                turret.zeroOnMark(hw::refresh);
            }

            // ---------- turret (limp = FLOAT so it can be turned by hand onto the mark; never powered then) ----------
            if (out.turretLimp != limp && turret.motor() != null) {
                turret.motor().setZeroPowerBehavior(out.turretLimp ? DcMotor.ZeroPowerBehavior.FLOAT
                        : DcMotor.ZeroPowerBehavior.BRAKE);
            }
            limp = out.turretLimp;
            if (limp) {
                turret.stop();
            } else {
                turret.drive(t, out.turretPower, out.readTurretAmps);
            }

            // ---------- drive ({FL, FR, BL, BR} = MecanumMix order) ----------
            for (int i = 0; i < 4; i++) {
                LR1Hardware.power(wheels[i], out.drive[i]);
            }

            // ---------- flywheel ----------
            shooter.setTargetRpm(out.shooterRpm);
            shooter.update(t, volts);

            // ---------- feed FIRST (kicker, indexer), rollers, then the blocker LAST ----------
            if (hw.kicker != null) {
                double kick = out.kicker;
                if (LR1Config.BLOCKER_V17) {                // review G11: the proof-kick cutoff AT the write
                    kick = v17.kickerAtWrite(clock.seconds(), kick);
                }
                hw.kicker.setPower(kick);
                if (LR1Config.BLOCKER_V17) {
                    v17.kickerWritten(clock.seconds(), kick);   // the proof window starts at the first real write
                }
            }
            indexer.fwdCap.capA = LR1Config.BLOCKER_V17 ? out.indexerCapA : Double.NaN;   // v12.1: no cap
            indexer.set(t, out.indexer, out.readIndexerAmps);
            rollers.set(t, out.rollers, out.readRollerAmps);
            if (hw.blocker != null) {
                hw.blocker.setPosition(LR1Config.blockerPos(out.blockerRetract));
            }
            blockerOpen = hw.blocker != null && out.blockerRetract;

            // ---------- scoop ----------
            switch (out.scoop) {
                case DEPLOY:
                    hw.servoTo(hw.scoop, LR1Config.SCOOP_DEPLOY_POS);
                    break;
                case STOW:
                    hw.servoTo(hw.scoop, LR1Config.SCOOP_STOW_POS);
                    break;
                case PWM_OFF:
                    hw.servoOff(hw.scoop);
                    break;
                default:
                    break;
            }

            if (out.rumbleMs > 0) {
                DriverPad.rumble(gamepad1, gamepad2, out.rumbleMs);
            }

            // ---------- log + telemetry ----------
            ShotSolver s = logic.solver();
            // every loop while a volley runs (dips / baseline per loop, review 4 #6), else every 2nd
            if (loop % 2 == 0 || logic.busy()) {
                Object[] x = logic.logTail();               // shoot, held, intake, shots, dip, dipBaseValid, gate
                log.row(t, loopMs, in.poseX, in.poseY, Math.toDegrees(in.heading), in.poseHealthy ? 1 : 0,
                        s.realDistanceIn, s.distanceIn, in.turretDeg, logic.turretTargetDeg(), in.shooterRpm,
                        out.shooterRpm, in.shooterReady ? 1 : 0, logic.aimed() ? 1 : 0, x[0], x[1], x[2],
                        out.kicker, indexer.lastOut(), rollers.lastOut(), x[3], x[4], x[5], x[6], shooter.amps(),
                        shooter.diagnosis());
            }
            if (loop % cfg.telemetryEvery == 0) {
                for (String l : logic.describe(in)) {         // first line: "Last button: X -> ..."
                    telemetry.addLine(l);
                }
                for (String w : out.warnings) {
                    telemetry.addLine("!! " + w);
                }
                if (LR1Config.BLOCKER_V17) {
                    telemetry.addData("Blocker v17", "%s  balls %s", v17.status(), v17.balls() < 0 ? "?" : v17.balls());
                }
                telemetry.addData("Localizer", loc.status());
                telemetry.addData("Loop", "%.0f ms%s  battery %.1f V", loopMs, loopMs > 40 ? " SLOW" : "", volts);
                telemetry.addData("Drive dbg", "stick ly %.2f lx %.2f rx %.2f -> FL %.2f FR %.2f BL %.2f BR %.2f",
                        in.ly, in.lx, in.rx,
                        out.drive[0], out.drive[1], out.drive[2], out.drive[3]);
                telemetry.update();
            }
        }
    }
}
