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
import org.firstinspires.ftc.teamcode.lr1.logic.AutoFlow;
import org.firstinspires.ftc.teamcode.lr1.logic.HoldToConfirm;
import org.firstinspires.ftc.teamcode.lr1.logic.ShootInterlock;
import org.firstinspires.ftc.teamcode.lr1.pedro.LR1PedroConstants;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Turret;

import java.util.List;

/**
 * LR1 parking AUTOs ({@link ParkPlan}, {@link ParkSequencer}): no shooting, the turret stays still. 13 Dec: the robot
 * starts with the REAR bumper on the wall and the INTAKE toward the HIVE; leg 0 drives FORWARD. INIT (gamepad 1):
 * A / B = park slot, D-pad LEFT = start CELL WALL / RIGHT = ALLIANCE WALL (8 Dec: UNCONFIRMED at every INIT - an
 * unconfirmed start never drives), D-pad up / down = wait (s), HOLD X 1 s = turret zero on the mark (carried to the
 * TeleOp). Localization health is checked every loop: a 0.1 s loss stops the robot for the rest of AUTO; so do a
 * timed-out leg, a robot off its leg's line and the 28 s drive cut ({@link ParkSequencer}).
 */
public abstract class LR1ParkAutoBase extends LinearOpMode {
    public static final double PARK_SPEED = 0.6;   // fraction of top speed

    protected abstract AutoField.Alliance alliance();

    protected abstract ParkPlan.Mode mode();

    private LR1Hardware hw;
    private Follower follower;
    private Turret turret;
    private CsvLog log;
    private boolean poseGoodAtEnd = false, normalExit = false;
    /** started at PLAY (null before): the 28 s drive cut, also enforced at the drive write (GatedDrivetrain) */
    private ElapsedTime clock;

    @Override
    public void runOpMode() {
        hw = new LR1Hardware(hardwareMap);
        try {
            runAuto();
            normalExit = true;                               // an exception never publishes the pose
        } finally {
            boolean interrupted = Thread.interrupted();
            hw.stopAll();
            if (turret != null) {
                interrupted |= turret.settleAndRemember(hw::refresh, 0.3);   // keep a STOP that arrived meanwhile
            }
            if (follower != null) {
                follower.stop();
                follower.drivetrain.stop();
            }
            if (poseGoodAtEnd && normalExit && freshHealthy()) {
                PoseSession.markValidFromAuto("LR1 PARK AUTO ended with a healthy pose");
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
        PoseSession.invalidate("LR1 PARK AUTO INIT");         // 8 Dec bug bash (BB05 #6): no stale pose from before
        turret = new Turret(hw.turret);
        String pedroProblem = null;
        try {
            // after LR1Hardware (runOpMode): Pedro's motor settings (FLOAT, run mode) must be the last ones written
            follower = LR1PedroConstants.createFollower(hardwareMap,
                    () -> clock == null ? null : ParkSequencer.driveRefusal(clock.seconds()));
        } catch (RuntimeException e) {
            pedroProblem = "Pedro could not start: " + e.getMessage();
        }
        if (pedroProblem == null && !LR1PedroConstants.FORESIGHT_TUNED) {
            pedroProblem = "Pedro NOT TUNED: this AUTO will not drive";
        }
        if (hw.blocker != null) {
            hw.blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS);
        }

        AutoField.Start start = null;                        // 8 Dec: UNCONFIRMED at every INIT (BB05 #1)
        AutoField.Slot slot = AutoField.Slot.A;
        double wait = ParkPlan.defaultWait(mode());
        boolean lastUp = false, lastDown = false;
        HoldToConfirm zeroHold = new HoldToConfirm(1.0);
        while (opModeInInit()) {
            hw.refresh();
            if (gamepad1.a || gamepad2.a) {
                slot = AutoField.Slot.A;
            } else if (gamepad1.b || gamepad2.b) {
                slot = AutoField.Slot.B;
            }
            start = ParkPlan.chooseStart(start, (gamepad1.dpad_left || gamepad2.dpad_left), (gamepad1.dpad_right || gamepad2.dpad_right));
            if ((gamepad1.dpad_up || gamepad2.dpad_up) && !lastUp) {
                wait = ParkPlan.clampWait(wait + 1);
            }
            if ((gamepad1.dpad_down || gamepad2.dpad_down) && !lastDown) {
                wait = ParkPlan.clampWait(wait - 1);
            }
            lastUp = (gamepad1.dpad_up || gamepad2.dpad_up);
            lastDown = (gamepad1.dpad_down || gamepad2.dpad_down);
            if (zeroHold.update(getRuntime(), (gamepad1.x || gamepad2.x), Math.abs(turret.velDegS()) < 5.0)) {
                turret.zeroOnMark(hw::refresh);
                gamepad1.rumble(300);
                gamepad2.rumble(300);
            }

            telemetry.addLine("LR1 " + mode().label + "  " + alliance());
            telemetry.addData("Park slot (A / B)", slot.label);
            telemetry.addLine((start == null ? "!! START " : "Start ") + ParkPlan.startMark(start));
            telemetry.addData("Wait (D-pad up/down)", "%.0f s %s", wait, mode() == ParkPlan.Mode.LEAVE_BALLS
                    ? "(drives FORWARD off the wall at once, parks after this)" : "(then drives forward off the wall and parks)");
            if (mode() == ParkPlan.Mode.LEAVE_BALLS) {
                for (String l : ParkPlan.LEAVE_BALLS_SETUP) {
                    telemetry.addLine(l);
                }
                if (start == AutoField.Start.ALLIANCE_WALL && slot == AutoField.Slot.B) {
                    telemetry.addLine("!! Slot B is next to this start: put the balls on the FLOWER side, not the "
                            + "LOADING ZONE side");
                }
            }
            telemetry.addData("Turret", turret.zeroCarried() ? "zero carried (HOLD X 1 s to re-zero)"
                    : turret.zeroed() ? "zeroed on the mark" : "turn it onto the mark, HOLD X 1 s (for the TeleOp)");
            if (pedroProblem != null) {
                telemetry.addLine("!! " + pedroProblem);
            }
            if (LR1Config.BLOCKER_V17) {
                telemetry.addData("Blocker", LR1Config.blockerLine());
            }
            telemetry.addData("Not configured", hw.missingText());
            telemetry.addData("Battery", "%.2f V", hw.volts());
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }
        clock = new ElapsedTime();                           // review: the 28 s cut counts from PLAY, not setup

        boolean confirmed = start != null;
        boolean drive = follower != null && LR1PedroConstants.FORESIGHT_TUNED && confirmed;
        if (!confirmed) {
            start = AutoField.Start.CELL_WALL;               // only for the screen / log: it never drives, never seeds
        }
        AutoField.Pose startPose = ParkPlan.start(alliance(), start);
        List<AutoField.Pose> legs = ParkPlan.legs(alliance(), start, slot);
        ParkSequencer seq = new ParkSequencer(legs, mode(), wait, startPose);
        AutoFlow.LocalizationWatch watch = new AutoFlow.LocalizationWatch();
        PoseSession.invalidate("AUTO running");
        if (follower != null && confirmed) {
            // again after INIT: nothing may have left the drive on LR1Hardware's raw power (RUN_WITHOUT_ENCODER)
            LR1PedroConstants.setDriveRunMode(hardwareMap, LR1PedroConstants.DRIVE_RUN_MODE);
            follower.setPose(pedro(startPose));
        }
        log = new CsvLog("park", "t", "step", "leg", "x", "y", "headingDeg", "busy", "health");
        String fault = null;
        boolean cutDone = false;                             // the 28 s cut latched (drive zeroed, never again)
        while (opModeIsActive()) {
            double t = clock.seconds();
            if (!cutDone && ParkSequencer.driveRefusal(t) != null) {
                stopDriving();                                // review 3: zero power BEFORE any (maybe stalled) read
                cutDone = true;
            }
            hw.refresh();
            t = clock.seconds();
            if (!cutDone && ParkSequencer.driveRefusal(t) != null) {
                stopDriving();                                // review 4: the cut passed during the refresh
                cutDone = true;
            }
            if (follower != null && !cutDone && ParkSequencer.followerMayRun(t, seq.step())) {
                follower.update();                            // never on / after the cut loop
                t = clock.seconds();                          // review 2: sequence on the time AFTER the update
            } else if (follower != null) {
                follower.localizer.update();                  // review 2: DONE / FAULT / cut - fresh pose, no drive
            }
            String health = localizationHealth();
            String latched = watch.update(t, health);
            boolean busy = follower != null && follower.isBusy();
            boolean wasActive = seq.legActive();
            AutoField.Pose target = drive ? seq.update(t, health == null, latched, busy,
                    health == null ? here(startPose) : null) : null;
            if (latched != null && fault == null) {
                fault = "LOCALIZATION LOST: " + latched + " - stopped";
            } else if (seq.fault() != null && fault == null) {
                fault = seq.fault();                          // timeout / off the line / 28 s: stopped, never skips
            }
            if (seq.step() == ParkSequencer.Step.FAULT || (wasActive && !seq.legActive() && target == null)) {
                stopDriving();
            }
            if (target != null) {
                follower.follow(path(follower.pose(), pedro(target)));
            }
            turret.stop();                                    // never turns; keeps the zero for the TeleOp
            poseGoodAtEnd = confirmed && health == null && fault == null;

            AutoField.Pose here = here(startPose);
            log.row(t, seq.step().toString(), seq.leg(), here.x, here.y, here.headingDeg, busy,
                    health == null ? "" : health);
            telemetry.addData("Step", "%s  leg %d/%d", seq.step(), Math.min(seq.leg() + 1, legs.size()), legs.size());
            if (seq.step() == ParkSequencer.Step.WAIT) {
                telemetry.addData("Parking in", "%.1f s", Math.max(0, seq.waitS() - t));
            }
            if (!drive) {
                telemetry.addLine("!! NOT DRIVING: " + (!confirmed ? "START NOT CONFIRMED in INIT (D-pad LEFT / RIGHT)"
                        : pedroProblem != null ? pedroProblem : "no Pedro"));
            }
            if (fault != null) {
                telemetry.addLine("!! " + fault);
            }
            telemetry.addData("Pose", "%.1f, %.1f in  %.0f deg", here.x, here.y, here.headingDeg);
            telemetry.addData("Park", "%s  %s", slot, legs.get(legs.size() - 1));
            telemetry.update();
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

    /** review 2: one FRESH Pinpoint read at the exit must be healthy before the pose is published for the TeleOp */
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
        // the short way round: 90 -> 0 deg must turn 90 deg, not 270 (ParkPlan never plans a 180)
        double end = from.heading() + ParkPlan.shortTurnRad(from.heading(), to.heading());
        double speed = LR1PedroConstants.legSpeed(PARK_SPEED, from, to);
        return line(from, to).linear(from.heading(), end)
                .with(LR1PedroConstants.foresightConfig.maxPathSpeed.at(speed));
    }
}
