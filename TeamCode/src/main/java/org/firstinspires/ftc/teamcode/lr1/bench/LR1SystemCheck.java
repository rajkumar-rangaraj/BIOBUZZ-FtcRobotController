package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/*
 * LR1 wiring check: steps through EVERY device of the hardware map (SOFTWARE_PLAN), shows its config name, the
 * PLANNED port and where the configuration really put it, the direction, and the encoder count + sign.
 * Wheels off the ground / mechanisms free. Missing devices are listed and skipped (bench).
 *
 *   D-pad UP / DOWN   previous / next device
 *   A (hold)          motor +power / kicker +power / servo position UP (slowly)
 *   B (hold)          motor -power / kicker -power / servo position DOWN
 *   X                 servo to 0.5 (centre)        BACK  encoder zero
 *   Y                 mark this device OK          RB    mark it WRONG (name / port / direction / encoder sign)
 * The encoder sign is judged automatically while A is held: + power must give + counts.
 */
@TeleOp(name = "LR1 System Check (wiring)", group = "LR1 Bench")
public class LR1SystemCheck extends LR1BenchBase {

    private final Map<String, String> verdict = new LinkedHashMap<>();

    @Override
    public void runOpMode() {
        setUp("LR1 System Check");
        List<String> items = new ArrayList<>();
        for (String m : LR1Config.MOTORS) {
            items.add(m);
        }
        for (String s : LR1Config.SERVOS) {
            items.add(s);
        }
        items.add(LR1Config.PINPOINT);
        for (String i : items) {
            verdict.put(i, hw.missing.contains(i) ? "MISSING" : "untested");
        }
        CsvLog log = new CsvLog("systemcheck", "t", "device", "plannedPort", "actualPort", "result", "detail");
        showIntro("LR1 System Check - wheels off the ground, mechanisms free",
                "D-pad up/down device, hold A = +, hold B = -, Y = OK, RB = WRONG");

        int idx = 0;
        int startTicks = 0;
        boolean wasRunning = false;
        String encVerdict = "";
        double servoPos = 0.5;
        com.qualcomm.robotcore.util.ElapsedTime runTimer = new com.qualcomm.robotcore.util.ElapsedTime();
        while (opModeIsActive()) {
            hw.refresh();
            boolean down = gamepad1.dpadDownWasPressed(), up = gamepad1.dpadUpWasPressed();
            if (down || up) {
                hw.stopAll();
                idx = (idx + (up ? items.size() - 1 : 1)) % items.size();
                encVerdict = "";
                wasRunning = false;
                Servo s = positionServo(items.get(idx));
                servoPos = s != null && !Double.isNaN(s.getPosition()) ? s.getPosition() : 0.5;
            }
            String name = items.get(idx);
            DcMotorEx m = hw.motorByName(name);
            boolean plus = gamepad1.a, minus = gamepad1.b;

            if (m != null) {
                if (gamepad1.backWasPressed()) {
                    m.setMode(com.qualcomm.robotcore.hardware.DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                    m.setMode(com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                }
                double pw = name.equals(LR1Config.TURRET) ? 0.15 : name.equals(LR1Config.SHOOTER) ? 0.3 : 0.25;
                double cmd = plus ? pw : minus ? -pw : 0;
                if (name.equals(LR1Config.TURRET)) {
                    hw.setTurretPower(cmd);
                } else {
                    m.setPower(cmd);
                }
                int pos = m.getCurrentPosition();
                if ((plus || minus) && !wasRunning) {
                    startTicks = pos;
                    runTimer.reset();
                }
                if ((plus || minus) && runTimer.seconds() > 0.4) {
                    int d = pos - startTicks;
                    if (Math.abs(d) < 10) {
                        encVerdict = "NO COUNTS: encoder cable in the wrong port / unplugged?";
                    } else if ((d > 0) == plus) {
                        encVerdict = "encoder sign OK (+power -> +counts, " + d + ")";
                    } else {
                        encVerdict = "encoder sign REVERSED vs power (" + d + "): motor leads or direction?";
                    }
                }
                wasRunning = plus || minus;
            } else if (name.equals(LR1Config.KICKER) && hw.kicker != null) {
                hw.kicker.setPower(plus ? 0.5 : minus ? -0.5 : 0);
            } else {
                Servo s = positionServo(name);
                if (s != null) {
                    boolean move = plus || minus;
                    if (plus) {
                        servoPos = Range.clip(servoPos + 0.002, 0, 1);
                    }
                    if (minus) {
                        servoPos = Range.clip(servoPos - 0.002, 0, 1);
                    }
                    if (gamepad1.xWasPressed()) {
                        servoPos = 0.5;
                        move = true;
                    }
                    if (move) {
                        s.setPosition(servoPos);
                    }
                }
            }
            if (name.equals(LR1Config.PINPOINT) && hw.pinpoint != null) {
                hw.pinpoint.update();
                if (gamepad1.backWasPressed()) {
                    hw.pinpoint.resetPosAndIMU();
                }
            }

            HardwareDevice dev = device(name);
            if (gamepad1.yWasPressed() && dev != null) {
                verdict.put(name, "OK");
                log.row(clock.seconds(), name, LR1Config.plannedPort(name), LR1Hardware.where(dev), "OK", encVerdict);
                gamepad1.rumble(150);
            }
            if (gamepad1.rightBumperWasPressed() && dev != null) {
                verdict.put(name, "WRONG");
                log.row(clock.seconds(), name, LR1Config.plannedPort(name), LR1Hardware.where(dev), "WRONG", encVerdict);
                gamepad1.rumble(600);
            }

            if (screenDue()) {
                telemetry.addLine(String.format("DEVICE %d / %d:  \"%s\"   [%s]", idx + 1, items.size(), name,
                        verdict.get(name)));
                telemetry.addData("Planned port", LR1Config.plannedPort(name));
                telemetry.addData("Configured at", LR1Hardware.where(dev));
                telemetry.addData("+ should mean", LR1Config.expectedPlus(name));
                if (m != null) {
                    telemetry.addData("Direction", "%s   power %.2f", m.getDirection(), m.getPower());
                    telemetry.addData("Encoder", "%d ticks  %.0f t/s  (%.1f rev)", m.getCurrentPosition(), m.getVelocity(),
                            m.getCurrentPosition() / LR1Config.ticksPerRev(name));
                    telemetry.addData("Current", "%.2f A", LR1Hardware.amps(m));
                    telemetry.addLine(encVerdict);
                } else if (name.equals(LR1Config.KICKER) && hw.kicker != null) {
                    telemetry.addData("Kicker", "power %.2f  %s", hw.kicker.getPower(), LR1Hardware.pwmState(hw.kicker));
                } else if (positionServo(name) != null) {
                    telemetry.addData("Servo", "position %.3f (= %.0f deg of 300)  %s", servoPos,
                            servoPos * LR1Config.SERVO_RANGE_DEG, LR1Hardware.pwmState(positionServo(name)));
                } else if (name.equals(LR1Config.PINPOINT) && hw.pinpoint != null) {
                    telemetry.addData("Pinpoint", "%s", hw.pinpoint.getDeviceStatus());
                    telemetry.addData("Pods raw", "X %d  Y %d (push fwd: X up, push left: Y up)", hw.pinpoint.getEncoderX(),
                            hw.pinpoint.getEncoderY());
                    telemetry.addData("Pose", "x %.1f  y %.1f mm  h %.1f deg", hw.pinpoint.getPosX(DistanceUnit.MM),
                            hw.pinpoint.getPosY(DistanceUnit.MM), hw.pinpoint.getHeading(AngleUnit.DEGREES));
                } else {
                    telemetry.addLine("MISSING in the configuration - add \"" + name + "\" or skip (bench)");
                }
                int ok = 0, wrong = 0, open = 0;
                for (String v : verdict.values()) {
                    ok += v.equals("OK") ? 1 : 0;
                    wrong += v.equals("WRONG") ? 1 : 0;
                    open += v.equals("untested") ? 1 : 0;
                }
                telemetry.addLine(String.format("SUMMARY: %d OK, %d WRONG, %d untested, %d missing  -> %s", ok, wrong,
                        open, hw.missing.size(), wrong == 0 && open == 0 && hw.missing.isEmpty() ? "PASS"
                                : wrong > 0 ? "FAIL" : "incomplete"));
                telemetry.addData("Battery", "%.2f V", hw.volts());
                telemetry.update();
            }
        }
        hw.stopAll();
        for (Map.Entry<String, String> e : verdict.entrySet()) {
            log.row(clock.seconds(), e.getKey(), LR1Config.plannedPort(e.getKey()), LR1Hardware.where(device(e.getKey())),
                    "FINAL " + e.getValue(), "");
        }
        log.close();
    }

    private Servo positionServo(String name) {
        return name.equals(LR1Config.SCOOP) ? hw.scoop : name.equals(LR1Config.BLOCKER) ? hw.blocker : null;
    }

    private HardwareDevice device(String name) {
        DcMotorEx m = hw.motorByName(name);
        if (m != null) {
            return m;
        }
        switch (name) {
            case LR1Config.KICKER: return hw.kicker;
            case LR1Config.SCOOP: return hw.scoop;
            case LR1Config.BLOCKER: return hw.blocker;
            case LR1Config.PINPOINT: return hw.pinpoint;
            default: return null;
        }
    }
}
