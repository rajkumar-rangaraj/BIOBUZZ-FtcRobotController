package org.firstinspires.ftc.teamcode.lr1.bench;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;

import java.util.Locale;

/**
 * Drop gate (blocker) test from a BROWSER, no Driver Hub (9 Dec): laptop on 37102-RC -> http://192.168.43.1:8080/dash
 * -> pick this OpMode, INIT, START; edit Configuration -> GateAngleWeb. Only the blocker servo moves.
 * <p>
 * Plain SERVO degrees (0..300 = position 0..1). At START the servo goes to START_SERVO_DEG (the servo has no
 * feedback, so this first move is at full speed), then every new TARGET_SERVO_DEG is reached SLOWLY at
 * SPEED_DEG_S. Today's code: 0.30 = 90, 0.525 = 157.5 (MANUAL BLOCK), 0.75 = 225 (RETRACT).
 */
@Config("GateAngleWeb")
@TeleOp(name = "LR1 Gate Angle Test (web)", group = "LR1 Bench")
public class LR1BenchGateAngleWeb extends LinearOpMode {
    /** where the servo goes at START */
    public static double START_SERVO_DEG = 157.5;
    /** where it then turns to, slowly */
    public static double TARGET_SERVO_DEG = 157.5;
    /** slow-turn speed, servo degrees per second */
    public static double SPEED_DEG_S = 15;
    /** true = PWM off (gate limp) */
    public static boolean LIMP = false;

    static double clampDeg(double d) {
        return Double.isFinite(d) ? Math.max(0, Math.min(LR1Config.SERVO_RANGE_DEG, d)) : START_SERVO_DEG;
    }

    @Override
    public void runOpMode() {
        Telemetry tm = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        LR1Hardware hw = new LR1Hardware(hardwareMap);
        try {
            while (opModeInInit()) {
                tm.addLine("GATE TEST - only the blocker moves, after START. Fingers away from the gate.");
                tm.addData("blocker", hw.blocker == null ? "NOT CONFIGURED (Servo 'blocker')" : LR1Hardware.where(hw.blocker));
                tm.addData("At START goes to", "%.1f servo deg, then turns slowly to TARGET_SERVO_DEG", clampDeg(START_SERVO_DEG));
                tm.update();
            }
            ElapsedTime clock = new ElapsedTime();
            double now = clampDeg(START_SERVO_DEG), lastT = 0;
            boolean wasLimp = false;
            while (opModeIsActive()) {
                double t = clock.seconds(), dt = Math.min(0.1, t - lastT);
                lastT = t;
                double target = clampDeg(TARGET_SERVO_DEG), step = Math.max(1, SPEED_DEG_S) * dt;
                now += Math.max(-step, Math.min(step, target - now));
                if (hw.blocker != null) {
                    if (LIMP) {
                        if (!wasLimp) {
                            hw.servoOff(hw.blocker);
                        }
                    } else {
                        hw.servoTo(hw.blocker, now / LR1Config.SERVO_RANGE_DEG);
                    }
                }
                wasLimp = LIMP;
                tm.addData("Servo now", LIMP ? "LIMP (PWM off)" : String.format(Locale.US, "%.1f deg (position %.3f)%s",
                        now, now / LR1Config.SERVO_RANGE_DEG, Math.abs(target - now) < 0.05 ? "" : "  turning..."));
                tm.addData("Target", "%.1f deg at %.0f deg/s", target, Math.max(1, SPEED_DEG_S));
                tm.addData("Code today", "MANUAL BLOCK 157.5 | others BLOCK 90 | RETRACT 225");
                tm.addData("PWM", LR1Hardware.pwmState(hw.blocker));
                tm.update();
                sleep(20);
            }
        } finally {
            hw.servoOff(hw.blocker);
        }
    }
}
