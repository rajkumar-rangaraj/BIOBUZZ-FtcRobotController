package org.firstinspires.ftc.teamcode.lr1.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.localization.LR1Localizer;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.firstinspires.ftc.teamcode.lr1.subsystems.ProtectedMotor;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Turret;

/**
 * LR1 competition TeleOp (one driver, gamepad 1; layout in {@link TeleOpLogic} and README_LR1.md). This class only
 * moves values between the hardware and {@link TeleOpLogic} (pure, unit tested):
 * <ul>
 *   <li>loop: clear the bulk cache (MANUAL), update the localizer, read inputs, run the logic, write the outputs in
 *       the safe order: kicker + indexer FIRST, the blocker LAST;</li>
 *   <li>turret through {@link Turret} (no move before the zero, soft limits, slow zone, guard), flywheel through
 *       {@link Shooter} (4000 RPM cap, ShooterGuard), indexer + rollers through {@link ProtectedMotor} (MotorGuard);
 *       currents only when the logic asks (each is a hub command), battery every 10th loop, telemetry every 4th;</li>
 *   <li>{@link LR1Hardware#stopAll()} in finally (also on a crash).</li>
 * </ul>
 * INIT: turret by hand onto the alignment mark + X (zero). Robot STILL on the start mark + A = Pinpoint IMU
 * calibration + start pose (otherwise the Pinpoint keeps the pose it has, e.g. from AUTO - VERIFY).
 */
public abstract class LR1TeleOpBase extends LinearOpMode {
    protected abstract FieldConstants.Alliance alliance();

    private LR1Hardware hw;
    private CsvLog log;

    @Override
    public void runOpMode() {
        hw = new LR1Hardware(hardwareMap);
        try {
            runTeleOp();
        } finally {
            hw.stopAll();                                   // feed first, motors, blocker to BLOCK, scoop safe
            if (log != null) {
                log.close();
            }
        }
    }

    private void runTeleOp() {
        TeleOpConfig cfg = new TeleOpConfig();
        Turret turret = new Turret(hw.turret);
        Shooter shooter = new Shooter(hw.shooter);
        ProtectedMotor indexer = new ProtectedMotor(LR1Config.INDEXER, hw.indexer);
        indexer.guard.stallPower = LR1Config.INDEXER_STALL_POWER;
        ProtectedMotor rollers = new ProtectedMotor(LR1Config.ROLLERS, hw.rollers);
        LR1Localizer loc = LocalizerProvider.create(hw, turret, alliance());
        TeleOpLogic logic = new TeleOpLogic(alliance(), cfg, ShotTable.lr1());
        TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
        if (hw.blocker != null) {
            hw.blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS);
        }
        telemetry.setMsTransmissionInterval(100);

        boolean lastX = false, lastA = false;
        while (opModeInInit()) {
            hw.refresh();
            loc.update();
            if (gamepad1.x && !lastX) {
                turret.zeroOnMark();
                gamepad1.rumble(200);
            }
            if (gamepad1.a && !lastA) {
                if (loc instanceof PinpointOnlyLocalizer) {
                    ((PinpointOnlyLocalizer) loc).calibrateAtStart();
                } else {
                    loc.resetToStart();
                }
                gamepad1.rumble(200);
            }
            lastX = gamepad1.x;
            lastA = gamepad1.a;
            telemetry.addLine("LR1 TeleOp " + alliance() + "  - one driver, gamepad 1");
            for (String l : TeleOpLogic.gamepadDiagram()) {
                telemetry.addLine(l);
            }
            telemetry.addLine("INIT: X = turret ON THE MARK (zero)   A = robot STILL on the start mark (pose)");
            telemetry.addData("Turret", turret.present() ? (turret.zeroed() ? "zeroed" : "NOT ZEROED - turn onto the "
                    + "mark, press X") : "missing");
            telemetry.addData("Pose", "%.1f, %.1f in  %.0f deg  %s", loc.xIn(), loc.yIn(),
                    Math.toDegrees(loc.headingRad()), loc.isHealthy() ? "healthy" : "UNHEALTHY");
            telemetry.addData("Start mark", FieldConstants.start(alliance()).toString());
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

        log = new CsvLog("teleop", "t", "loopMs", "x", "y", "headingDeg", "healthy", "dist", "virtDist", "turretDeg",
                "turretTarget", "rpm", "targetRpm", "ready", "aimed", "shoot", "held", "intake", "kicker", "indexer",
                "rollers", "gate");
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
            in.lx = gamepad1.left_stick_x;
            in.ly = gamepad1.left_stick_y;
            in.rx = gamepad1.right_stick_x;
            in.lt = gamepad1.left_trigger;
            in.rt = gamepad1.right_trigger;
            in.a = gamepad1.a;
            in.b = gamepad1.b;
            in.x = gamepad1.x;
            in.y = gamepad1.y;
            in.lb = gamepad1.left_bumper;
            in.rb = gamepad1.right_bumper;
            in.up = gamepad1.dpad_up;
            in.down = gamepad1.dpad_down;
            in.left = gamepad1.dpad_left;
            in.right = gamepad1.dpad_right;
            in.back = gamepad1.back;
            in.start = gamepad1.start;
            in.l3 = gamepad1.left_stick_button;
            in.r3 = gamepad1.right_stick_button;
            in.poseX = loc.xIn();
            in.poseY = loc.yIn();
            in.heading = loc.headingRad();
            in.vx = loc.vxInPerS();
            in.vy = loc.vyInPerS();
            in.poseHealthy = loc.isHealthy();
            in.hasTurret = turret.present();
            in.hasShooter = shooter.present();
            in.hasIndexer = indexer.present();
            in.hasRollers = rollers.present();
            in.hasKicker = hw.kicker != null;
            in.hasBlocker = hw.blocker != null;
            in.hasScoop = hw.scoop != null;
            in.turretZeroed = turret.zeroed();
            in.turretDeg = turret.deg();
            in.turretFault = turret.guard().faulted() ? turret.guard().reason() : null;
            in.shooterRpm = shooter.rpm();
            in.shooterTargetRpm = shooter.targetRpm();
            in.shooterReady = shooter.ready();
            in.shooterFault = shooter.faulted() ? shooter.faultReason() : null;
            in.idxTicks = indexer.ticks();
            in.idxVel = indexer.vel();
            in.idxAmps = indexer.lastAmps();                 // read in last loop's set() when the logic asked
            in.idxSent = indexer.lastOut();
            in.indexerFault = indexer.jammed() ? "INDEXER JAM: " + indexer.guard.lastReason() : null;
            in.rollerAmps = rollers.lastAmps();
            in.rollerVel = rollers.vel();
            in.rollerFault = rollers.jammed() ? "ROLLER JAM: " + rollers.guard.lastReason() : null;

            TeleOpLogic.Outputs out = logic.update(in);

            // ---------- one-shot requests ----------
            if (out.resetPoseToStart) {
                loc.resetToStart();
            }
            if (out.resetHeading && Double.isFinite(loc.xIn()) && Double.isFinite(loc.yIn())) {
                loc.resetTo(loc.xIn(), loc.yIn(), out.resetHeadingRad);
            }
            if (out.clearFaults) {
                shooter.resetFault();
                indexer.guard.reset();
                rollers.guard.reset();
            }
            if (out.zeroTurret) {
                turret.zeroOnMark();
            }

            // ---------- turret (limp = FLOAT so it can be turned by hand onto the mark) ----------
            if (out.turretLimp != limp && turret.motor() != null) {
                turret.motor().setZeroPowerBehavior(out.turretLimp ? DcMotor.ZeroPowerBehavior.FLOAT
                        : DcMotor.ZeroPowerBehavior.BRAKE);
            }
            limp = out.turretLimp;
            if (limp && out.turretJog != 0) {
                turret.driveBench(t, out.turretJog);        // <= 0.15, guard on; unzeroed: +-20 deg window only
            } else if (limp) {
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
                hw.kicker.setPower(out.kicker);
            }
            indexer.set(t, out.indexer, out.readIndexerAmps);
            rollers.set(t, out.rollers, out.readRollerAmps);
            if (hw.blocker != null) {
                hw.blocker.setPosition(out.blockerRetract ? LR1Config.BLOCKER_RETRACT_POS : LR1Config.BLOCKER_BLOCK_POS);
            }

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
                gamepad1.rumble(out.rumbleMs);
            }

            // ---------- log + telemetry ----------
            ShotSolver s = logic.solver;
            if (loop % 2 == 0) {
                log.row(t, loopMs, in.poseX, in.poseY, Math.toDegrees(in.heading), in.poseHealthy ? 1 : 0,
                        s.realDistanceIn, s.distanceIn, in.turretDeg, logic.turretTargetDeg(), in.shooterRpm,
                        out.shooterRpm, in.shooterReady ? 1 : 0, logic.aimed() ? 1 : 0, logic.shoot.seq.state(),
                        logic.held(), logic.intake.status(), out.kicker, indexer.lastOut(), rollers.lastOut(),
                        logic.shotProblem() == null ? "" : logic.shotProblem());
            }
            if (loop % cfg.telemetryEvery == 0) {
                for (String w : out.warnings) {
                    telemetry.addLine("!! " + w);
                }
                for (String l : logic.describe(in)) {
                    telemetry.addLine(l);
                }
                telemetry.addData("Localizer", loc.status());
                telemetry.addData("Loop", "%.0f ms%s  battery %.1f V", loopMs, loopMs > 40 ? " SLOW" : "", volts);
                telemetry.update();
            }
        }
    }
}
