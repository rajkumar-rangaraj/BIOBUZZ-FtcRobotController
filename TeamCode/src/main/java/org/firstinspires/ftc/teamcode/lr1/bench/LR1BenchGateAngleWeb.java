package org.firstinspires.ftc.teamcode.lr1.bench;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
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
 * SPEED_DEG_S. Today's code (10 Dec, every OpMode): LOCK = 85 deg (0.283), UNLOCK = 0 deg (0.0). Measured: 0 = axle
 * fully out, 60 = half way in, 157.5 / 225 = fully in.
 */
@Config("GateAngleWeb")
@Disabled // 11 Dec OpMode cleanup: gate angle measured (LOCK 85), done
@TeleOp(name = "LR1 Gate Angle Test (web)", group = "LR1 Bench")
public class LR1BenchGateAngleWeb extends LinearOpMode {
    /** where the servo goes at START */
    public static double START_SERVO_DEG = 85;
    /** where it then turns to, slowly */
    public static double TARGET_SERVO_DEG = 85;
    /** slow-turn speed, servo degrees per second */
    public static double SPEED_DEG_S = 15;
    /** true = PWM off (gate limp) */
    public static boolean LIMP = false;

    static double clampDeg(double d) {
        return Double.isFinite(d) ? Math.max(0, Math.min(LR1Config.SERVO_RANGE_DEG, d))
                : LR1Config.BLOCKER_BLOCK_POS * LR1Config.SERVO_RANGE_DEG;
    }

    /**
     * The value the DASHBOARD holds (9 Dec: the dashboard's copy of this class is not the one the SDK runs - its
     * static fields never changed here), else the static field's default.
     */
    static Object cfg(String name, Object fallback) {
        final Object[] out = {fallback};
        try {
            FtcDashboard.getInstance().withConfigRoot(root -> {
                com.acmerobotics.dashboard.config.variable.CustomVariable group =
                        (com.acmerobotics.dashboard.config.variable.CustomVariable) root.getVariable("GateAngleWeb");
                Object v = group == null || group.getVariable(name) == null ? null : group.getVariable(name).getValue();
                if (v != null) {
                    out[0] = v;
                }
            });
        } catch (RuntimeException e) {
            return fallback;
        }
        return out[0];
    }

    static double num(String name, double fallback) {
        Object v = cfg(name, fallback);
        return v instanceof Number ? ((Number) v).doubleValue() : fallback;
    }

    @Override
    public void runOpMode() {
        Telemetry tm = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        LR1Hardware hw = new LR1Hardware(hardwareMap);
        try {
            while (opModeInInit()) {
                tm.addLine("GATE TEST - only the blocker moves, after START. Fingers away from the gate.");
                tm.addData("blocker", hw.blocker == null ? "NOT CONFIGURED (Servo 'blocker')" : LR1Hardware.where(hw.blocker));
                tm.addData("At START goes to", "%.1f servo deg, then turns slowly to TARGET_SERVO_DEG",
                        clampDeg(num("START_SERVO_DEG", START_SERVO_DEG)));
                tm.update();
            }
            ElapsedTime clock = new ElapsedTime();
            double now = clampDeg(num("START_SERVO_DEG", START_SERVO_DEG)), lastT = 0;
            boolean wasLimp = false;
            while (opModeIsActive()) {
                double t = clock.seconds(), dt = Math.min(0.1, t - lastT);
                lastT = t;
                double speed = Math.max(1, num("SPEED_DEG_S", SPEED_DEG_S));
                boolean limp = Boolean.TRUE.equals(cfg("LIMP", LIMP));
                double target = clampDeg(num("TARGET_SERVO_DEG", TARGET_SERVO_DEG)), step = speed * dt;
                now += Math.max(-step, Math.min(step, target - now));
                if (hw.blocker != null) {
                    if (limp) {
                        if (!wasLimp) {
                            hw.servoOff(hw.blocker);
                        }
                    } else {
                        hw.servoTo(hw.blocker, now / LR1Config.SERVO_RANGE_DEG);
                    }
                }
                wasLimp = limp;
                tm.addData("Servo now", limp ? "LIMP (PWM off)" : String.format(Locale.US, "%.1f deg (position %.3f)%s",
                        now, now / LR1Config.SERVO_RANGE_DEG, Math.abs(target - now) < 0.05 ? "" : "  turning..."));
                tm.addData("Target", "%.1f deg at %.0f deg/s", target, speed);
                tm.addData("Code today", "LOCK %.0f | UNLOCK %.0f servo deg (every OpMode)",
                        LR1Config.BLOCKER_BLOCK_POS * LR1Config.SERVO_RANGE_DEG,
                        LR1Config.BLOCKER_RETRACT_POS * LR1Config.SERVO_RANGE_DEG);
                tm.addData("PWM", LR1Hardware.pwmState(hw.blocker));
                tm.update();
                sleep(20);
            }
        } finally {
            hw.servoOff(hw.blocker);
        }
    }
}
