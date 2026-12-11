package org.firstinspires.ftc.teamcode.lr1.teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.lr1.auto.FlowerCollect;
import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.localization.PoseSession;
import org.firstinspires.ftc.teamcode.lr1.subsystems.ProtectedMotor;

/**
 * "LR1 Scoop Flower" (11 Dec): drive as MANUAL and scoop POLLEN from a FLOWER ({@link ScoopFlowerLogic}: A = AUTO
 * COLLECT here, X = MANUAL COLLECT, B = cancel, Y = clear JAM). Never shoots: flywheel 0, kicker 0, gate LOCKED
 * every loop. The turret is never powered. The Pinpoint is only read (never reset): the AUTO collect moves relative
 * to where A was pressed. Log: /sdcard/lr1/scoopflower_*.csv.
 */
@TeleOp(name = "LR1 Scoop Flower", group = "LR1")
public class LR1ScoopFlower extends LinearOpMode {
    private CsvLog log;

    @Override
    public void runOpMode() {
        LR1Hardware hw = new LR1Hardware(hardwareMap);
        try {
            run(hw);
        } finally {
            boolean interrupted = Thread.interrupted();
            hw.stopAll();                                    // gate stays / goes LOCKED (it never opens here)
            if (log != null) {
                log.close();
            }
            if (interrupted || Thread.interrupted()) {
                Thread.currentThread().interrupt();
            }
        }
    }

    private void run(LR1Hardware hw) {
        hw.driveSpeedControl();                              // as MANUAL: equal wheel speeds
        TeleOpConfig cfg = new TeleOpConfig();
        ScoopFlowerLogic logic = new ScoopFlowerLogic(cfg);
        ProtectedMotor indexer = new ProtectedMotor(LR1Config.INDEXER, hw.indexer);
        indexer.guard.stallPower = LR1Config.INDEXER_STALL_POWER;
        ProtectedMotor rollers = new ProtectedMotor(LR1Config.ROLLERS, hw.rollers);
        TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
        DcMotorEx[] wheels = {hw.fl, hw.fr, hw.bl, hw.br};
        telemetry.setMsTransmissionInterval(100);

        while (opModeInInit()) {
            telemetry.addLine("LR1 Scoop Flower - scoop STOWED (up) at the start");
            for (String l : ScoopFlowerLogic.help()) {
                telemetry.addLine(l);
            }
            telemetry.addLine("Coach rule: start EMPTY - it stops by time, it cannot count the balls yet");
            telemetry.addData("Pad", DriverPad.which(gamepad1, gamepad2));
            telemetry.addData("Not configured", hw.missingText());
            telemetry.addData("Battery", "%.2f V", hw.volts());
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }
        if (hw.blocker != null) {
            hw.servoTo(hw.blocker, LR1Config.BLOCKER_BLOCK_POS);   // gate LOCKED (position, then PWM)
        }
        PoseSession.consumeAutoCarry();                      // as MANUAL
        ElapsedTime clock = new ElapsedTime();
        log = new CsvLog("scoopflower", "t", "lx", "ly", "rx", "A", "B", "X", "Y", "state", "x", "y", "headingDeg",
                "rollers", "indexer", "idxVel", "scoop", "FL", "FR", "BL", "BR", "lastButton");
        int loop = 0;
        while (opModeIsActive()) {
            hw.refresh();
            double t = clock.seconds();
            in.t = t;
            DriverPad.read(in, gamepad1, gamepad2);
            AutoField.Pose pose = pinpointPose(hw);

            ScoopFlowerLogic.Out o = logic.update(in, pose, rollers.jammed(), indexer.jammed(), indexer.vel(),
                    hw.scoop != null, -1);
            if (o.clearJams) {
                indexer.guard.clearJam();
                rollers.guard.clearJam();
            }
            for (int i = 0; i < 4; i++) {
                LR1Hardware.power(wheels[i], o.drive[i]);
            }
            // never shoot; feed first, scoop last
            if (hw.kicker != null) {
                hw.kicker.setPower(0);
            }
            LR1Hardware.power(hw.shooter, 0);
            boolean readAmps = loop++ % 3 == 0;
            indexer.set(t, o.indexer, readAmps && o.indexer != 0);
            rollers.set(t, o.rollers, readAmps && o.rollers != 0);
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
            if (o.rumbleMs > 0) {
                DriverPad.rumble(gamepad1, gamepad2, o.rumbleMs);
            }
            FlowerCollect fc = logic.collect;
            log.row(t, in.lx, in.ly, in.rx, in.a ? 1 : 0, in.b ? 1 : 0, in.x ? 1 : 0, in.y ? 1 : 0, fc.state(),
                    pose == null ? "" : pose.x, pose == null ? "" : pose.y, pose == null ? "" : pose.headingDeg,
                    rollers.lastOut(), indexer.lastOut(), indexer.vel(), o.scoop, o.drive[0], o.drive[1], o.drive[2],
                    o.drive[3], logic.lastButton().replace(',', ';'));
            if (loop % 4 == 0) {
                telemetry.addLine("Last button: " + logic.lastButton());
                if (logic.scoopUnknown()) {
                    telemetry.addLine("!! SCOOP STATE UNKNOWN: drive clear of any FLOWER (slow), then press B to lift it");
                }
                telemetry.addData("Collect", fc.status());
                if (fc.fault() != null) {
                    telemetry.addLine("!! " + fc.fault());
                }
                telemetry.addData("Collector / indexer", "%.2f / %.2f  %s%s", rollers.lastOut(), indexer.lastOut(),
                        rollers.jammed() ? "COLLECTOR JAM (Y) " : "", indexer.jammed() ? "INDEXER JAM (Y)" : "");
                telemetry.addData("Scoop", LR1Hardware.pwmState(hw.scoop));
                telemetry.addData("Pinpoint", pose == null ? "NO POSE (A refused, X works)" : "ok");
                for (String l : ScoopFlowerLogic.help()) {
                    telemetry.addLine(l);
                }
                telemetry.update();
            }
        }
    }

    /** the Pinpoint's own pose (inches, deg); null = missing / not READY / not finite */
    private static AutoField.Pose pinpointPose(LR1Hardware hw) {
        if (hw.pinpoint == null) {
            return null;
        }
        try {
            hw.pinpoint.update();
            if (hw.pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
                return null;
            }
            double x = hw.pinpoint.getPosX(DistanceUnit.INCH), y = hw.pinpoint.getPosY(DistanceUnit.INCH);
            double h = hw.pinpoint.getHeading(AngleUnit.DEGREES);
            return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(h) ? new AutoField.Pose(x, y, h) : null;
        } catch (RuntimeException e) {
            return null;
        }
    }
}
