package org.firstinspires.ftc.teamcode.lr1.test;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.logic.CheckEvaluators;
import org.firstinspires.ftc.teamcode.lr1.logic.CheckEvaluators.Push;
import org.firstinspires.ftc.teamcode.lr1.logic.CheckResult;
import org.firstinspires.ftc.teamcode.lr1.logic.PoseMath;

import java.util.EnumMap;
import java.util.Map;
import org.firstinspires.ftc.teamcode.lr1.localization.PoseSession;

/*
 * LR1 Pinpoint test (README_LR1.md, PEDRO_SETUP.md step 2). No motor moves: the robot is pushed BY HAND.
 *
 *   live: x / y / heading, raw pod counts, status, loop rate of the Pinpoint
 *   X              reset the pose AND recalibrate the IMU (robot still on the floor!)
 *   D-pad L / R    choose the guided check: FORWARD 1 m, LEFT 1 m, ROTATE 360 deg
 *   A              start the check here (put the robot against a tape mark first)
 *   A again        finish -> PASS / FAIL with the reason;  B = cancel
 *
 * FORWARD: push the robot straight forward exactly 1000 mm (tape measure), X must go up 1000 +- 30 mm.
 * LEFT:    push it straight LEFT exactly 1000 mm, Y must go up 1000 +- 30 mm.
 * ROTATE:  turn it one full turn on the spot (about its centre, e.g. over a tape cross) back onto the same tape line;
 *          heading 360 +- 3 deg, end drift < 50 mm AND never more than 120 mm away from the start DURING the turn
 *          (WARN above 75 mm; wrong pod offsets move the reported centre round a circle that closes at 360 deg).
 */
@Disabled // 11 Dec OpMode cleanup: superseded by the Pedro Localization Test / Pinpoint tuner and the Field Tour
@TeleOp(name = "LR1 Pinpoint Test", group = "LR1 Test")
public class LR1PinpointTest extends LR1CheckBase {

    @Override
    protected void runBench() {
        if (!setUp("LR1 Pinpoint Test", LR1Config.PINPOINT)) {
            return;
        }
        GoBildaPinpointDriver p = hw.pinpoint;
        CsvLog log = new CsvLog("pinpointtest", "t", "check", "dxMm", "dyMm", "dHeadingDeg", "maxDevMm", "verdict",
                "detail");
        Map<Push, CheckResult> results = new EnumMap<>(Push.class);
        showIntro("LR1 PINPOINT TEST - pushes by hand, no motor moves",
                "X = reset + IMU calibrate (robot still), D-pad L/R = check, A = start / finish");

        Push kind = Push.FORWARD;
        boolean measuring = false;
        double x0 = 0, y0 = 0, h0 = 0, maxDev = 0;
        PoseMath.Unwrapper turn = new PoseMath.Unwrapper();
        String msg = "";
        while (opModeIsActive()) {
            p.update();
            double x = p.getPosX(DistanceUnit.MM), y = p.getPosY(DistanceUnit.MM);
            double h = p.getHeading(AngleUnit.RADIANS);
            turn.update(h);
            if (measuring) {
                maxDev = Math.max(maxDev, Math.hypot(x - x0, y - y0));
            }

            if (gamepad1.xWasPressed() && !measuring) {
                p.resetPosAndIMU();
                PoseSession.invalidate("LR1 Pinpoint Test reset the Pinpoint pose");
                msg = "Reset + IMU calibration: keep the robot still for 0.5 s";
            }
            boolean right = gamepad1.dpadRightWasPressed(), left = gamepad1.dpadLeftWasPressed();
            if (!measuring && (right || left)) {
                Push[] all = Push.values();
                int d = right ? 1 : all.length - 1;
                kind = all[(kind.ordinal() + d) % all.length];
                msg = "";
            }
            if (gamepad1.bWasPressed() && measuring) {
                measuring = false;
                msg = "cancelled";
            }
            if (gamepad1.aWasPressed()) {
                if (!measuring) {
                    x0 = x;
                    y0 = y;
                    h0 = h;
                    turn.reset();
                    turn.update(h);
                    maxDev = 0;
                    measuring = true;
                    msg = instruction(kind);
                } else {
                    double[] d = PoseMath.robotFrameDelta(x0, y0, h0, x, y);
                    double dh = Math.toDegrees(turn.total());
                    CheckResult r = p.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY
                            ? CheckResult.fail("Pinpoint status %s", p.getDeviceStatus())
                            : CheckEvaluators.pinpointPush(kind, d[0], d[1], dh, maxDev);
                    results.put(kind, r);
                    log.row(clock.seconds(), kind.toString(), d[0], d[1], dh, maxDev, r.verdict.toString(), r.detail);
                    measuring = false;
                    msg = kind + ": " + r;
                    gamepad1.rumble(r.passed() ? 150 : 700);
                }
            }

            if (screenDue()) {
                telemetry.addData("Status", "%s   %.0f Hz", p.getDeviceStatus(), p.getFrequency());
                telemetry.addData("Pose", "x %.1f  y %.1f mm   heading %.2f deg", x, y, Math.toDegrees(h));
                telemetry.addData("Pods raw", "X %d   Y %d  (push fwd: X up, push LEFT: Y up)", p.getEncoderX(),
                        p.getEncoderY());
                telemetry.addData("Set-up", "4-bar pods, X pod %+.0f mm (left +), Y pod %+.0f mm (fwd +), dirs %s / %s",
                        LR1Config.PINPOINT_X_POD_OFFSET_MM, LR1Config.PINPOINT_Y_POD_OFFSET_MM,
                        LR1Hardware.PINPOINT_X_DIR, LR1Hardware.PINPOINT_Y_DIR);
                telemetry.addLine("");
                telemetry.addLine("Check: " + kind + (measuring ? "   MEASURING (A = finish, B = cancel)" : "   (A = start)"));
                if (measuring) {
                    double[] d = PoseMath.robotFrameDelta(x0, y0, h0, x, y);
                    telemetry.addData("Since start", "fwd %.0f mm  left %.0f mm  turned %.1f deg  max away %.0f mm",
                            d[0], d[1], Math.toDegrees(turn.total()), maxDev);
                }
                if (!msg.isEmpty()) {
                    telemetry.addLine(">> " + msg);
                }
                for (Push k : Push.values()) {
                    CheckResult r = results.get(k);
                    telemetry.addLine(String.format("  %-8s %s", k, r == null ? "not run" : r.toString()));
                }
                telemetry.addData("Log", log.status());
                telemetry.update();
            }
        }
        log.close();
    }

    private static String instruction(Push kind) {
        switch (kind) {
            case FORWARD: return "Push the robot straight FORWARD exactly 1000 mm, then press A";
            case LEFT: return "Push the robot straight LEFT exactly 1000 mm, then press A";
            default: return "Turn the robot ONE full turn on the spot back onto the tape line, then press A";
        }
    }
}
