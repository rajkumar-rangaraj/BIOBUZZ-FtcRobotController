package org.firstinspires.ftc.teamcode.lr1.auto;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.localization.PoseSession;
import org.firstinspires.ftc.teamcode.lr1.logic.AimGate;
import org.firstinspires.ftc.teamcode.lr1.logic.AutoFlow;
import org.firstinspires.ftc.teamcode.lr1.logic.BlockerSequence;
import org.firstinspires.ftc.teamcode.lr1.logic.HoldToConfirm;
import org.firstinspires.ftc.teamcode.lr1.logic.ShootInterlock;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.firstinspires.ftc.teamcode.lr1.pedro.LR1PedroConstants;
import org.firstinspires.ftc.teamcode.lr1.subsystems.ProtectedMotor;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Turret;
import org.firstinspires.ftc.teamcode.lr1.teleop.ShotSolver;
import org.firstinspires.ftc.teamcode.lr1.teleop.TeleOpConfig;

/**
 * LR1 AUTO skeleton: start at the BIOBUZZ CELL-wall start, spin up + aim the turret at the CELL, fire the preloads with
 * the v12.1 blocker sequence, park in slot A. It compiles and is safe, but it is NOT match-ready:
 * <ul>
 *   <li>TODO(hardware) start / shot / park poses are the BIOBUZZ placeholders (AutoField, 18 in robot) - measure LR1;</li>
 *   <li>aim: the TeleOp's AUDIENCE CELL ({@link AutoAim}, FieldConstants) + ShotSolver (turret axis, table offset,
 *       no shot outside the table); TODO(hardware) VERIFY the CELL places and the shot table - TEST_PLAN S0 / S2;</li>
 *   <li>TODO(hardware) Pedro must be tuned first (LR1PedroConstants.FORESIGHT_TUNED); until then it does not drive;</li>
 *   <li>TODO turret loading flow (SOFTWARE_PLAN LOAD RANGE / G407 counting) - only the kicker feeds here;</li>
 *   <li>TODO Plan A (GARDEN, partner preloads, FLOWER, 2 TIPs) from SOFTWARE_PLAN "AUTO".</li>
 * </ul>
 * INIT: turn the turret by hand onto the alignment mark (13 Dec: shooter over the intake = 0) and press X (zero).
 * Without the zero the turret does not move.
 * Shooting interlocks ({@link ShootInterlock}): blocker, kicker, indexer, shooter and turret configured, turret zeroed,
 * no turret / shooter / indexer fault - else AUTO skips straight to PARK and shows why. Feeding also waits for the
 * turret aim (AimGate: within 2 deg for 0.2 s; aim loss stops the feed at once, no grace). Shooting also needs a
 * healthy localization: follower started, Pinpoint READY, finite pose, and while Pedro is untuned the pose within 2 in
 * of the known start pose. Localization health (follower, Pinpoint READY, finite pose) is checked EVERY loop in every
 * step ({@link AutoFlow}): a loss for 0.1 s latches LOCALIZATION_FAULT - follower stopped, drive motors 0, feed off,
 * blocker closed on stillness, no parking. A fault during the volley stops
 * the feed, closes the blocker once everything is still and parks. Turret current is read every loop (harness limit),
 * indexer current while it is commanded (MotorGuard stall power 0.15 for the 0.19 / 0.20 operating powers).
 */
public abstract class LR1AutoBase extends LinearOpMode {
    public static final int PRELOADS = 4;                 // SOFTWARE_PLAN AUTO: "fire 4 preloads"
    public static final double SPIN_UP_MAX_S = 3.0;
    public static final double SHOOT_MAX_S = 8.0;
    /** AUTO period length and the turret hold-still time at its end (zero carry-over, review 2 #6) */
    public static final double AUTO_LENGTH_S = 30.0, TURRET_SETTLE_S = 0.5;
    private boolean turretSettling = false;
    public static final double PARK_SPEED = 0.6;          // fraction of top speed
    public static final double TURRET_KP = 0.01;          // power per deg, TUNE
    /** untuned Pedro: shooting only while the pose is within this of the known start pose */
    public static final double START_POSE_TOL_IN = 2.0;

    protected abstract AutoField.Alliance alliance();

    private final AutoFlow.LocalizationWatch locWatch = new AutoFlow.LocalizationWatch();

    private LR1Hardware hw;
    private Follower follower;
    private Turret turret;
    private Shooter shooter;
    private ProtectedMotor indexer;
    private final BlockerSequence blocker = new BlockerSequence();
    private final org.firstinspires.ftc.teamcode.lr1.logic.DipDetector dips =
            new org.firstinspires.ftc.teamcode.lr1.logic.DipDetector();
    private final AimGate aimGate = new AimGate();
    private final ShotTable table = ShotTable.lr1();
    /** the TeleOp's shot geometry + gates (turret axis, 42 mm table offset, no clamped RPM) - review 4 #1 */
    private final ShotSolver solver = new ShotSolver();
    private final TeleOpConfig shotCfg = new TeleOpConfig();
    private final ElapsedTime clock = new ElapsedTime();
    private double backOffStart = Double.NaN;
    private boolean poseGoodAtEnd = false, normalExit = false;
    /** the blocker was commanded RETRACT last (8 Dec bug bash BB10 #1: a crash must not BLOCK on a moving feed) */
    private boolean blockerOpen = false;
    private CsvLog log;

    @Override
    public void runOpMode() {
        hw = new LR1Hardware(hardwareMap);
        try {
            runAuto();
            normalExit = true;                               // an exception never publishes the pose
        } finally {
            // STOP interrupts this thread: clear the flag for the stop writes / the settle, restore it afterwards
            boolean interrupted = Thread.interrupted();
            // feed first, then motors; the blocker BLOCKs at once only if it was not open - an open one (a crash
            // mid-volley) BLOCKs once the feed is seen still, as the RED / BLUE TeleOp's shutdown
            boolean canCommand = !LR1Hardware.dangerousWritesBlocked();
            hw.stopAll(!blockerOpen);
            if (blockerOpen && canCommand) {
                interrupted |= hw.blockWhenFeedStill(0.30, 0.35);
            }
            if (turret != null) {
                interrupted |= turret.settleAndRemember(hw::refresh, 0.3);  // the zero carried to the TeleOp
            }
            if (follower != null) {
                follower.stop();
                follower.drivetrain.stop();
            }
            if (poseGoodAtEnd && normalExit) {
                PoseSession.markValidFromAuto("LR1 AUTO ended with a healthy pose (VERIFY Pedro leaves field coordinates)");
            }
            if (log != null) {
                log.close();
            }
            if (interrupted || Thread.interrupted()) {
                Thread.currentThread().interrupt();
            }
        }
    }

    private void runAuto() {
        PoseSession.invalidate("LR1 AUTO INIT");             // 8 Dec bug bash (BB05 #6): no stale pose from before
        turret = new Turret(hw.turret);
        shooter = new Shooter(hw.shooter);
        indexer = new ProtectedMotor(LR1Config.INDEXER, hw.indexer);
        indexer.guard.stallPower = LR1Config.INDEXER_STALL_POWER;
        String pedroProblem = null;
        try {
            follower = LR1PedroConstants.createFollower(hardwareMap);
        } catch (RuntimeException e) {
            pedroProblem = "Pedro could not start: " + e.getMessage();
        }
        if (pedroProblem == null && !LR1PedroConstants.FORESIGHT_TUNED) {
            pedroProblem = "Pedro NOT TUNED (LR1PedroConstants.FORESIGHT_TUNED): AUTO does not drive; it shoots from "
                    + "the start pose only if the interlocks pass";
        }
        // ONE start pose source (review 1 Dec #7): lr1.localization.StartPoses (13 Dec: rear on the audience wall,
        // intake toward the HIVE, tracking centre 7.99 in off it) - the same pose the TeleOp's resetToStart uses.
        AutoField.Pose start = AutoAim.start(alliance());
        AutoField.Pose park = AutoField.slot(AutoField.Slot.A).forAlliance(alliance());
        if (hw.blocker != null) {
            hw.blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS);
        }
        log = new CsvLog("auto", "t", "step", "x", "y", "headingDeg", "turretDeg", "rpm", "targetRpm", "blocker",
                "shots", "turretAmps", "indexerAmps", "shotDist", "noShootReason");

        // X: a deliberate 1 s hold with the turret still (a button held from before must be released first)
        HoldToConfirm zeroHold = new HoldToConfirm(1.0);
        while (opModeInInit()) {
            hw.refresh();
            boolean still = Math.abs(turret.velDegS()) < 5.0;
            if (zeroHold.update(getRuntime(), gamepad1.x, still)) {
                turret.zeroOnMark(hw::refresh);
                gamepad1.rumble(300);
            }
            telemetry.addLine("LR1 AUTO " + alliance() + " (SKELETON - see TODOs)");
            telemetry.addLine("Place: " + org.firstinspires.ftc.teamcode.lr1.localization.StartPoses.INIT_TEXT);
            telemetry.addData("Turret", turret.zeroCarried() ? "zero carried (check the lines; HOLD X 1 s to re-zero)"
                    : turret.zeroed() ? "zeroed on the mark" : "turn it onto the mark, HOLD X 1 s");
            String why = interlock();
            if (why == null && follower == null) {
                why = "NO SHOOTING: no localization (Pedro follower did not start)";
            }
            telemetry.addData("Shooting", why == null ? "OK (interlocks pass; pose checked at start)" : why);
            if (pedroProblem != null) {
                telemetry.addLine("!! " + pedroProblem);
            }
            telemetry.addData("Not configured", hw.missingText());
            telemetry.addData("Battery", "%.2f V", hw.volts());
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }
        clock.reset();
        boolean drive = follower != null && LR1PedroConstants.FORESIGHT_TUNED;
        PoseSession.invalidate("AUTO running");
        if (follower != null) {
            // again after INIT: nothing may have left the drive on LR1Hardware's raw power (RUN_WITHOUT_ENCODER)
            LR1PedroConstants.setDriveRunMode(hardwareMap, LR1PedroConstants.DRIVE_RUN_MODE);
            follower.setPose(pedro(start));
        }
        AutoFlow.Step step = AutoFlow.Step.SPIN_UP;
        double stepT = 0, volts = hw.volts();
        int loop = 0;
        String noShoot = "";
        boolean pathActive = false, pathDone = false;
        double pathT = 0;
        while (opModeIsActive()) {
            hw.refresh();
            double t = clock.seconds();
            if (loop++ % 10 == 0) {
                volts = hw.volts();                        // one hub command: not every loop
            }
            if (follower != null && step != AutoFlow.Step.LOCALIZATION_FAULT) {
                follower.update();
            }
            // localization health every loop, whatever the step: a latched loss stops all driving at once
            String health = localizationHealth();
            boolean healthyNow = health == null;
            String locFault = locWatch.update(t, health);
            AutoFlow.Step before = step;
            step = AutoFlow.onLocalization(step, locFault);
            if (step == AutoFlow.Step.LOCALIZATION_FAULT && before != AutoFlow.Step.LOCALIZATION_FAULT) {
                noShoot = "LOCALIZATION LOST: " + locFault + " - stopped, not parking";
                stopDriving();
                blocker.cancel();
            }
            // the TeleOp may trust the Pinpoint pose only if AUTO ends with a healthy, never-faulted localization
            poseGoodAtEnd = healthyNow && step != AutoFlow.Step.LOCALIZATION_FAULT;
            // unhealthy but not latched yet (debounce): hold still in the current step - no step change, no feed,
            // no driving; a path in progress is cancelled and restarted from the real pose once healthy again
            boolean locWait = AutoFlow.waitForLocalization(health, locFault);
            if (locWait) {
                stopDriving();
                pathActive = false;
            }
            AutoField.Pose here = here(start);
            // the TeleOp's CELL + shot geometry: wanted turret angle (unwrapped 0..360) and the table RPM
            AutoAim.solve(solver, here, alliance(), table, shotCfg);
            double turretTarget = solver.turretWantedDeg;  // NaN = no valid solution: the turret is not driven
            String why = interlock();
            if (why == null && healthyNow) {
                why = localization(drive, here, start);   // health is fine here: only the start-pose rule can say no
            }
            if (why == null && healthyNow && !solver.geometryOk()) {
                // e.g. distance outside the table (never a shot on a clamped RPM) or the CELL in the turret dead zone
                why = "NO SHOOTING: shot geometry - " + solver.geometryProblem();
            }
            // compare with the WANTED direction, not the legalised one: a CELL inside the 10 deg dead zone is never aimed
            double turretDeg = turret.deg();
            boolean aimed = false;
            if (locWait) {
                aimGate.reset();                           // the pose (and so the aim) is unknown this loop
            } else {
                aimed = aimGate.update(t, turretDeg, turretDeg + TurretMath.wrap180(turretTarget - turretDeg));
            }

            // round 2 N3: in the settle window the switch sends the turret nothing; turret.stop() below is the only command
            turretSettling = t >= AUTO_LENGTH_S - TURRET_SETTLE_S;
            switch (step) {
                case SPIN_UP:
                    if (why != null) {
                        noShoot = why;                     // never shoot without the interlocks: go park
                        step = AutoFlow.Step.PARK;
                        stepT = t;
                        break;
                    }
                    if (locWait) {
                        turretIdle(t);                     // wait in place for recovery or the latch
                        break;
                    }
                    shooter.setTargetRpm(solver.rpm);      // 0 without a valid solution
                    seekCell(t, turretTarget);
                    if (shooter.ready() || t - stepT > SPIN_UP_MAX_S) {
                        blocker.request();
                        step = AutoFlow.Step.SHOOT;
                        stepT = t;
                    }
                    break;
                case SHOOT:
                    if (locWait) {
                        turretIdle(t);
                    } else {
                        seekCell(t, turretTarget);
                    }
                    if (why != null) {
                        noShoot = why;
                        blocker.cancel();                  // feed stops at once, the blocker closes when still
                    }
                    shoot(t, PRELOADS - blocker.shots(), aimed);   // aimed = false while waiting: feed paused
                    if (why != null || blocker.shots() >= PRELOADS || t - stepT > SHOOT_MAX_S
                            || blocker.state() == BlockerSequence.State.FAULT_CLOSING
                            || blocker.state() == BlockerSequence.State.FAULT) {
                        blocker.cancel();
                        step = AutoFlow.Step.PARK;
                        stepT = t;
                    }
                    break;
                case PARK:
                    if (!turretSettling) {
                        turret.seek(t, TurretMath.MARK_DEG, TURRET_KP, true);
                    }
                    shoot(t, 0, false);                            // finishes CLOSING -> BLOCKED
                    shooter.setTargetRpm(0);
                    // the path starts (or restarts) only in a loop where the localization is healthy right now
                    if (!pathDone && !pathActive && AutoFlow.mayDrive(step, drive, healthyNow)) {
                        follower.follow(path(follower.pose(), pedro(park)));
                        pathActive = true;
                        pathT = t;
                    }
                    if (pathActive && t - pathT > 0.3 && !follower.isBusy()) {
                        pathActive = false;
                        pathDone = true;
                    }
                    boolean parked = !drive || pathDone;
                    if (parked && blocker.closed()) {
                        step = AutoFlow.Step.DONE;
                    }
                    break;
                case LOCALIZATION_FAULT:
                    // no driving, no shooting: drive motors 0 every loop, feed off, blocker closes on stillness
                    stopDriving();
                    turret.stop();
                    shooter.setTargetRpm(0);
                    blocker.cancel();
                    shoot(t, 0, false);
                    break;
                default:
                    turret.stop();
                    shooter.stop();
                    if (hw.kicker != null) {
                        hw.kicker.setPower(0);
                    }
                    indexer.stop();
                    if (hw.blocker != null) {
                        hw.blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS);
                    }
                    break;
            }
            if (step != AutoFlow.Step.DONE) {
                shooter.update(t, volts);
            }
            // review 2 #6: the last 0.5 s of AUTO the turret holds still (power 0, BRAKE) and its reading is remembered
            // every loop, so the zero carried into the TeleOp is a settled one
            if (turretSettling) {
                turret.stop();
            }
            log.row(t, step.toString(), here.x, here.y, here.headingDeg, turret.deg(), shooter.rpm(),
                    shooter.targetRpm(), (blocker.state() + " " + blocker.capNote()).trim(), blocker.shots(), turret.lastAmps(),
                    indexer.lastAmps(), solver.distanceIn, noShoot);
            telemetry.addData("Step", step);
            if (!noShoot.isEmpty()) {
                telemetry.addLine("!! " + noShoot);
            }
            telemetry.addData("Pose", "%.1f, %.1f in  %.0f deg", here.x, here.y, here.headingDeg);
            telemetry.addData("Shooter", "%.0f / %.0f RPM  ready %s", shooter.rpm(), shooter.targetRpm(), shooter.ready());
            telemetry.addData("Turret", "%.1f deg -> %.1f  %s", turret.deg(), solver.turretLegalDeg,
                    turret.guard().reason());
            telemetry.addData("Shot", "%s CELL  table dist %.1f in  %s", AutoAim.teleOpAlliance(alliance()),
                    solver.distanceIn, solver.geometryOk() ? "geometry ok" : solver.geometryProblem());
            telemetry.addData("Blocker", "%s  shots %d  %s %s", blocker.state(), blocker.shots(), blocker.fault(),
                    blocker.capNote());
            telemetry.addData("Aimed", aimed);
            telemetry.addData("Indexer", "%s  %.2f A", indexer.guard.state(), indexer.lastAmps());
            telemetry.update();
        }
    }

    /** turret toward the wanted CELL angle; a NaN target (no solution) = power 0, never a seek to a soft limit */
    private void seekCell(double t, double targetDeg) {
        if (turretSettling) {
            return;
        }
        if (Double.isFinite(targetDeg)) {
            // an aim DIRECTION: the legal position nearest to where the turret is (TurretMath.legalAim)
            turret.seek(t, TurretMath.legalAim(targetDeg, turret.deg()), TURRET_KP, true);
        } else {
            turret.drive(t, 0, true);
        }
    }

    /** turret power 0 with the guard watching - nothing in the end-of-AUTO settle window */
    private void turretIdle(double t) {
        if (!turretSettling) {
            turret.drive(t, 0, true);
        }
    }

    /** follower cancelled and every drive motor at 0 (also called every loop while in LOCALIZATION_FAULT) */
    private void stopDriving() {
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop();
        }
        for (com.qualcomm.robotcore.hardware.DcMotorEx m : new com.qualcomm.robotcore.hardware.DcMotorEx[]{
                hw.fl, hw.bl, hw.fr, hw.br}) {
            LR1Hardware.power(m, 0);
        }
    }

    /** follower started, Pinpoint READY, finite pose - checked every loop in every step (AutoFlow) */
    private String localizationHealth() {
        boolean poseFinite = false;
        if (follower != null) {
            com.pedropathing.math.Pose p = follower.pose();
            poseFinite = p != null && Double.isFinite(p.x()) && Double.isFinite(p.y()) && Double.isFinite(p.heading());
        }
        boolean pinpointReady = hw.pinpoint != null
                && hw.pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        return ShootInterlock.localizationHealth(follower != null, pinpointReady, poseFinite);
    }

    /** null = pose usable for aim + distance (follower, Pinpoint READY, finite pose, still on the start if not driving) */
    private String localization(boolean drive, AutoField.Pose here, AutoField.Pose start) {
        boolean poseFinite = false;
        if (follower != null) {
            com.pedropathing.math.Pose p = follower.pose();
            poseFinite = p != null && Double.isFinite(p.x()) && Double.isFinite(p.y()) && Double.isFinite(p.heading());
        }
        boolean pinpointReady = hw.pinpoint != null
                && hw.pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        // here() falls back to the start pose without a follower: the follower check above catches that case
        return ShootInterlock.localizationReason(follower != null, pinpointReady, poseFinite, drive,
                Math.hypot(here.x - start.x, here.y - start.y), START_POSE_TOL_IN);
    }

    /** null = may shoot; else why not (devices, turret zero, latched faults) */
    private String interlock() {
        return ShootInterlock.reason(hw.blocker != null, hw.kicker != null, indexer.present(), shooter.present(),
                turret.present(), turret.zeroed(), turret.guard().faulted() ? turret.guard().reason() : null,
                shooter.faulted() ? shooter.faultReason() : null,
                indexer.jammed() ? "INDEXER JAM: " + indexer.guard.lastReason() : null);
    }

    /**
     * One loop of the blocker sequence. Outputs in the safe order: kicker and indexer first, the blocker servo last
     * (it never closes while a feed output is still commanded).
     */
    private void shoot(double t, int ballsLeft, boolean aimed) {
        double rpm = shooter.rpm();
        // a ball out = a credible dip (3 % below the best reading of the last 0.1 s, finite only) while kicking
        boolean dip = dips.update(t, rpm, blocker.kicker(), shooter.targetRpm());
        double idxTicks = indexer.present() ? indexer.ticks() : Double.NaN;
        // signed: the back-off turns the indexer the NEGATIVE way; a missing indexer never "backs off"
        boolean backOffDone = !Double.isNaN(backOffStart) && !Double.isNaN(idxTicks)
                && backOffStart - idxTicks >= LR1Config.INDEXER_BACKOFF_TICKS;
        boolean indexerStill = !indexer.present() || Math.abs(indexer.vel()) < LR1Config.INDEXER_STILL_TPS;
        blocker.idxVelForLog = indexer.present() ? indexer.vel() : Double.NaN;
        // flywheel readiness (with the dip grace) and the turret aim (no grace) are separate inputs
        // the ready flag is from the last shooter update: THIS sample must be in the band too (review 2 #4)
        boolean bandNow = org.firstinspires.ftc.teamcode.lr1.logic.ReadyGate.shooterInBand(rpm, shooter.targetRpm());
        // review 4 #6: (re)start feeding only when the dip detector can see the ball (settled baseline)
        blocker.update(t, shooter.ready() && bandNow && dips.baselineValid(), aimed && bandNow, dip, backOffDone,
                !blocker.kicker(),
                indexerStill, ballsLeft);

        if (hw.kicker != null) {
            hw.kicker.setPower(blocker.kicker() ? LR1Config.KICKER_FEED_POWER : 0);
        }
        switch (blocker.indexer()) {
            case BACK_OFF:
                if (Double.isNaN(backOffStart)) {
                    backOffStart = idxTicks;
                }
                indexer.set(t, -LR1Config.INDEXER_BACKOFF_POWER, true);
                break;
            case FEED:
                backOffStart = Double.NaN;
                // the indexer may push a ball into the turret only inside the LOAD RANGE
                double p = shotCfg.inLoadRange(turret.deg()) ? LR1Config.INDEX_LOAD_POWER : 0;
                indexer.set(t, p, p != 0);
                break;
            default:
                backOffStart = Double.NaN;
                indexer.set(t, 0, false);
                break;
        }
        if (hw.blocker != null) {
            hw.blocker.setPosition(blocker.retract() ? LR1Config.BLOCKER_RETRACT_POS : LR1Config.BLOCKER_BLOCK_POS);
        blockerOpen = blocker.retract();
        }
    }

    private AutoField.Pose here(AutoField.Pose start) {
        if (follower == null) {
            return start;
        }
        com.pedropathing.math.Pose p = follower.pose();
        return new AutoField.Pose(p.x() - 72, p.y() - 72, Math.toDegrees(p.heading()));
    }

    /** field frame (AutoField, origin at the centre) -> Pedro (origin in a corner, inches, radians) */
    private static com.pedropathing.math.Pose pedro(AutoField.Pose p) {
        return new com.pedropathing.math.Pose(p.x + 72, p.y + 72, Math.toRadians(p.headingDeg));
    }

    private static Path path(com.pedropathing.math.Pose from, com.pedropathing.math.Pose to) {
        double speed = LR1PedroConstants.legSpeed(PARK_SPEED, from, to);
        return line(from, to).linear(from.heading(), to.heading())
                .with(LR1PedroConstants.foresightConfig.maxPathSpeed.at(speed));
    }
}
