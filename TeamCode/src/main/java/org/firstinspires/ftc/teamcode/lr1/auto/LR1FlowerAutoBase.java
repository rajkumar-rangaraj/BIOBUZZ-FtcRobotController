package org.firstinspires.ftc.teamcode.lr1.auto;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.localization.PoseSession;
import org.firstinspires.ftc.teamcode.lr1.logic.HoldToConfirm;
import org.firstinspires.ftc.teamcode.lr1.logic.ShootInterlock;
import org.firstinspires.ftc.teamcode.lr1.pedro.LR1PedroConstants;
import org.firstinspires.ftc.teamcode.lr1.subsystems.ProtectedMotor;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Turret;
import org.firstinspires.ftc.teamcode.lr1.teleop.TeleOpConfig;

/**
 * "LR1 COLLECT FLOWER + PARK" (11 Dec): LEAVE BALLS start (preloads on the floor, robot EMPTY), our alliance-wall
 * FLOWER collected with the scoop DOWN + collector + indexer (store), then the PARK AUTO's lane into the slot
 * ({@link FlowerAutoSequencer}, {@link FlowerCollect}, {@link FlowerPlan}). Never shoots: flywheel 0, kicker 0, gate
 * LOCKED every loop. The turret never moves. INIT (gamepad 1) as the PARK AUTOs: A / B = slot, D-pad LEFT = CELL WALL /
 * RIGHT = ALLIANCE WALL (unconfirmed = never drives), D-pad up / down = wait, HOLD X 1 s = turret zero.
 * The proven PARK / LEAVE BALLS AUTOs ({@link LR1ParkAutoBase}) are not changed.
 */
public abstract class LR1FlowerAutoBase extends LinearOpMode {
    public static final double DRIVE_SPEED = FlowerPlan.DRIVE_SPEED;

    protected abstract AutoField.Alliance alliance();

    private LR1Hardware hw;
    private Follower follower;
    private Turret turret;
    private CsvLog log;
    private boolean poseGoodAtEnd = false, normalExit = false;
    private ElapsedTime clock;

    @Override
    public void runOpMode() {
        hw = new LR1Hardware(hardwareMap);
        try {
            runAuto();
            normalExit = true;
        } finally {
            boolean interrupted = Thread.interrupted();
            hw.stopAll();                                    // scoop: PWM off unless resting at STOW
            if (turret != null) {
                interrupted |= turret.settleAndRemember(hw::refresh, 0.3);
            }
            if (follower != null) {
                follower.stop();
                follower.drivetrain.stop();
            }
            if (poseGoodAtEnd && normalExit && freshHealthy()) {
                PoseSession.markValidFromAuto("LR1 COLLECT FLOWER AUTO ended with a healthy pose");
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
        PoseSession.invalidate("LR1 COLLECT FLOWER AUTO INIT");
        turret = new Turret(hw.turret);
        String pedroProblem = null;
        try {
            follower = LR1PedroConstants.createFollower(hardwareMap,
                    () -> clock == null ? null : ParkSequencer.driveRefusal(clock.seconds()));
        } catch (RuntimeException e) {
            pedroProblem = "Pedro could not start: " + e.getMessage();
        }
        if (pedroProblem == null && !LR1PedroConstants.FORESIGHT_TUNED) {
            pedroProblem = "Pedro NOT TUNED: this AUTO will not drive";
        }
        ProtectedMotor indexer = new ProtectedMotor(LR1Config.INDEXER, hw.indexer);
        indexer.guard.stallPower = LR1Config.INDEXER_STALL_POWER;
        ProtectedMotor rollers = new ProtectedMotor(LR1Config.ROLLERS, hw.rollers);

        AutoField.Start start = null;
        AutoField.Slot slot = AutoField.Slot.A;
        double wait = 0;
        boolean lastUp = false, lastDown = false;
        HoldToConfirm zeroHold = new HoldToConfirm(1.0);
        while (opModeInInit()) {
            hw.refresh();
            if (gamepad1.a) {
                slot = AutoField.Slot.A;
            } else if (gamepad1.b) {
                slot = AutoField.Slot.B;
            }
            start = ParkPlan.chooseStart(start, gamepad1.dpad_left, gamepad1.dpad_right);
            AutoField.Start forWait = start == null ? AutoField.Start.CELL_WALL : start;
            double maxWait = FlowerPlan.maxWait(forWait, slot);
            if (gamepad1.dpad_up && !lastUp) {
                wait = Math.min(maxWait, wait + 1);
            }
            if (gamepad1.dpad_down && !lastDown) {
                wait = Math.max(0, wait - 1);
            }
            wait = Math.min(wait, maxWait);
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            if (zeroHold.update(getRuntime(), gamepad1.x, Math.abs(turret.velDegS()) < 5.0)) {
                turret.zeroOnMark(hw::refresh);
                gamepad1.rumble(300);
            }

            telemetry.addLine("LR1 COLLECT FLOWER + PARK  " + alliance() + "  (never shoots)");
            telemetry.addLine("FLOWER: the one on OUR ALLIANCE WALL (audience end) - tell the partner to keep clear");
            telemetry.addData("Park slot (A / B)", slot.label);
            telemetry.addLine((start == null ? "!! START " : "Start ") + ParkPlan.startMark(start));
            telemetry.addData("Wait (D-pad up/down)", "%.0f s (max %.0f: backs off at once, then waits)", wait,
                    maxWait);
            telemetry.addData("Estimate", "parked by %.1f s (worst case)",
                    FlowerPlan.totalSeconds(alliance(), forWait, slot, wait));
            telemetry.addLine("!! ROBOT EMPTY: all 4 preloads on the floor (it collects 4 at the FLOWER)");
            for (String l : ParkPlan.LEAVE_BALLS_SETUP) {
                telemetry.addLine(l);
            }
            if (start == AutoField.Start.ALLIANCE_WALL) {
                telemetry.addLine("ALLIANCE WALL start: it backs 24 in off the wall before moving toward the FLOWER");
            }
            telemetry.addLine("Scoop: commanded UP right after PLAY (no drive for 0.6 s); nothing moves in INIT");
            telemetry.addData("Turret", turret.zeroCarried() ? "zero carried (HOLD X 1 s to re-zero)"
                    : turret.zeroed() ? "zeroed on the mark" : "turn it onto the mark, HOLD X 1 s (for the TeleOp)");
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
        clock = new ElapsedTime();
        if (hw.blocker != null) {
            hw.servoTo(hw.blocker, LR1Config.BLOCKER_BLOCK_POS);   // gate LOCKED for the whole AUTO (position, then PWM)
        }

        boolean confirmed = start != null;
        boolean drive = follower != null && LR1PedroConstants.FORESIGHT_TUNED && confirmed;
        if (!confirmed) {
            start = AutoField.Start.CELL_WALL;
        }
        AutoField.Pose startPose = ParkPlan.start(alliance(), start);
        FlowerAutoSequencer seq = new FlowerAutoSequencer(alliance(), start, slot, wait, new TeleOpConfig());
        FlowerCollect.Motion motion = new FlowerCollect.Motion();
        PoseSession.invalidate("AUTO running");
        if (follower != null && confirmed) {
            LR1PedroConstants.setDriveRunMode(hardwareMap, LR1PedroConstants.DRIVE_RUN_MODE);
            follower.setPose(pedro(startPose));
        }
        log = new CsvLog("flower", "t", "phase", "step", "x", "y", "headingDeg", "busy", "health", "rollers",
                "indexer", "idxVel", "scoop", "drive0", "note", "rollerCmd", "rollerAmps", "rollerVel", "rollerGuard");
        String fault = null;
        boolean cutDone = false, pedroRan = false;   // review 1: no Pedro before the scoop is up
        int loop = 0;
        while (opModeIsActive()) {
            double t = clock.seconds();
            if (!cutDone && ParkSequencer.driveRefusal(t) != null) {
                stopDriving();
                cutDone = true;
            }
            hw.refresh();
            t = clock.seconds();
            if (!cutDone && ParkSequencer.driveRefusal(t) != null) {
                stopDriving();
                cutDone = true;
            }
            if (follower != null && !cutDone && drive && pedroRan) {
                follower.update();                           // APPROACH / PARK legs
                t = clock.seconds();
            } else if (follower != null) {
                follower.localizer.update();                 // COLLECT / DONE / FAULT / cut: fresh pose, Pedro idle
            }
            String health = localizationHealth();
            boolean busy = follower != null && follower.isBusy();
            AutoField.Pose here = health == null ? here(startPose) : null;
            motion.update(t, here);

            FlowerAutoSequencer.Out o = null;
            if (drive) {
                o = seq.update(t, health, busy, here, motion.still(), rollers.jammed(),
                        indexer.jammed(), indexer.vel());
                if (o.stopPedro) {
                    stopDriving();
                }
                if (o.follow != null && !cutDone) {
                    follower.follow(path(follower.pose(), pedro(o.follow)));
                }
                pedroRan = o.pedroDrives;
                if (!o.pedroDrives) {
                    double[] p = o.drive;
                    boolean may = !cutDone && ParkSequencer.driveRefusal(clock.seconds()) == null && p != null;
                    DcMotorEx[] wheels = {hw.fl, hw.fr, hw.bl, hw.br};
                    for (int i = 0; i < 4; i++) {
                        LR1Hardware.power(wheels[i], may ? p[i] : 0);   // the drive cut checked at the write
                    }
                }
            }
            // review 2: the sequencer owns the localization latch (Pedro phases 0.1 s; COLLECT: a recoverable dropout)
            if (seq.localizationLost() != null && fault == null) {
                fault = "LOCALIZATION LOST: " + seq.localizationLost() + " - stopped";
            } else if (seq.fault() != null && fault == null) {
                fault = seq.fault();
            }

            // ---- mechanisms: never shoot (flywheel 0, kicker 0, gate LOCKED), feed first, scoop last ----
            if (hw.kicker != null) {
                hw.kicker.setPower(0);
            }
            LR1Hardware.power(hw.shooter, 0);
            double idxCmd = o == null ? 0 : o.indexer, rolCmd = o == null ? 0 : o.rollers;
            boolean readAmps = loop++ % 3 == 0;
            indexer.set(t, idxCmd, readAmps && idxCmd != 0);
            rollers.set(t, rolCmd, readAmps && rolCmd != 0);
            if (o != null) {
                switch (o.scoop) {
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
            }
            turret.stop();
            poseGoodAtEnd = confirmed && drive && health == null && fault == null && !seq.hadDropout();

            AutoField.Pose shown = here(startPose);
            log.row(t, seq.phase(), seq.step().replace(',', ';'), shown.x, shown.y, shown.headingDeg, busy,
                    health == null ? "" : health, rollers.lastOut(), indexer.lastOut(), indexer.vel(),
                    o == null ? "" : o.scoop, o == null || o.drive == null ? 0 : o.drive[0],
                    seq.note().replace(',', ';'), rolCmd, rollers.lastAmps(), rollers.vel(), rollers.guard.state());
            if (loop % 4 == 0) {
                telemetry.addData("Step", seq.step());
                if (seq.phase() == FlowerAutoSequencer.Phase.APPROACH && seq.earlyNote() != null
                        && !"not on the last leg".equals(seq.earlyNote())) {
                    telemetry.addData("Early deploy", "not yet: %s", seq.earlyNote());
                }
                if (!seq.note().isEmpty()) {
                    telemetry.addLine((seq.phase() == FlowerAutoSequencer.Phase.NO_PARK ? "!! " : "") + seq.note());
                }
                if (!drive) {
                    telemetry.addLine("!! NOT DRIVING: " + (!confirmed ? "START NOT CONFIRMED in INIT (D-pad LEFT / RIGHT)"
                            : pedroProblem != null ? pedroProblem : "no Pedro"));
                }
                if (fault != null) {
                    telemetry.addLine("!! " + fault);
                }
                telemetry.addData("Collector / indexer", "%.2f / %.2f  %s%s", rollers.lastOut(), indexer.lastOut(),
                        rollers.jammed() ? "COLLECTOR JAM " : "", indexer.jammed() ? "INDEXER JAM" : "");
                telemetry.addData("Pose", "%.1f, %.1f in  %.0f deg", shown.x, shown.y, shown.headingDeg);
                telemetry.addData("Time", "%.1f s", t);
                telemetry.update();
            }
        }
    }

    private void stopDriving() {
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop();
        }
        for (DcMotorEx m : new DcMotorEx[]{hw.fl, hw.bl, hw.fr, hw.br}) {
            LR1Hardware.power(m, 0);
        }
    }

    private boolean freshHealthy() {
        try {
            hw.refresh();
            if (follower != null) {
                follower.localizer.update();
            }
            return localizationHealth() == null;
        } catch (RuntimeException e) {
            return false;
        }
    }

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

    private AutoField.Pose here(AutoField.Pose start) {
        if (follower == null) {
            return start;
        }
        com.pedropathing.math.Pose p = follower.pose();
        return new AutoField.Pose(p.x() - 72, p.y() - 72, Math.toDegrees(p.heading()));
    }

    private static com.pedropathing.math.Pose pedro(AutoField.Pose p) {
        return new com.pedropathing.math.Pose(p.x + 72, p.y + 72, Math.toRadians(p.headingDeg));
    }

    private static Path path(com.pedropathing.math.Pose from, com.pedropathing.math.Pose to) {
        double end = from.heading() + ParkPlan.shortTurnRad(from.heading(), to.heading());
        double speed = LR1PedroConstants.legSpeed(DRIVE_SPEED, from, to);
        return line(from, to).linear(from.heading(), end)
                .with(LR1PedroConstants.foresightConfig.maxPathSpeed.at(speed));
    }
}
