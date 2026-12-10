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
 * Drop gate (blocker) angle test from a BROWSER, no Driver Hub (9 Dec): laptop on 37102-RC ->
 * http://192.168.43.1:8080/dash -> pick this OpMode, INIT, START; edit the numbers under Configuration ->
 * GateAngleWeb. Only the blocker servo moves, and only after START.
 * <p>
 * Gate degrees as the coach counts them: gate 0..180 = the full servo swing 0.30..0.75 (135 servo deg), so
 * gate 90 = 0.525 (MANUAL's BLOCK) and 1 gate deg = 0.0025 position. Kept to GATE_MIN_DEG..GATE_MAX_DEG.
 */
@Config("GateAngleWeb")
@TeleOp(name = "LR1 Gate Angle Test (web)", group = "LR1 Bench")
public class LR1BenchGateAngleWeb extends LinearOpMode {
    /** the angle to hold (SWING off) */
    public static double GATE_DEG = 90;
    /** SWING on: go START_DEG <-> OPEN_DEG every SWING_EVERY_S */
    public static boolean SWING = false;
    public static double START_DEG = 90;
    public static double OPEN_DEG = 180;
    public static double SWING_EVERY_S = 1.5;
    /** true = PWM off (gate limp) */
    public static boolean LIMP = false;

    static final double GATE_MIN_DEG = 90, GATE_MAX_DEG = 250;

    /** gate degrees -> servo position (gate 0 = 0.30, gate 180 = 0.75), clamped to GATE_MIN..MAX_DEG */
    static double pos(double gateDeg) {
        double d = Double.isFinite(gateDeg) ? Math.max(GATE_MIN_DEG, Math.min(GATE_MAX_DEG, gateDeg)) : GATE_MIN_DEG;
        return 0.30 + d * 0.45 / 180.0;
    }

    @Override
    public void runOpMode() {
        Telemetry tm = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        LR1Hardware hw = new LR1Hardware(hardwareMap);
        try {
            while (opModeInInit()) {
                tm.addLine("GATE ANGLE TEST - only the blocker moves, after START. Fingers away from the gate.");
                tm.addData("blocker", hw.blocker == null ? "NOT CONFIGURED (Servo 'blocker')" : LR1Hardware.where(hw.blocker));
                tm.addLine("Edit Configuration -> GateAngleWeb: GATE_DEG, or SWING with START_DEG / OPEN_DEG");
                tm.update();
            }
            ElapsedTime clock = new ElapsedTime();
            boolean wasLimp = false;
            while (opModeIsActive()) {
                double deg = SWING ? ((long) (clock.seconds() / Math.max(0.3, SWING_EVERY_S)) % 2 == 0 ? START_DEG : OPEN_DEG)
                        : GATE_DEG;
                double p = pos(deg);
                if (hw.blocker != null) {
                    if (LIMP) {
                        if (!wasLimp) {
                            hw.servoOff(hw.blocker);
                        }
                    } else {
                        hw.servoTo(hw.blocker, p);
                    }
                }
                wasLimp = LIMP;
                tm.addData("Gate", LIMP ? "LIMP (PWM off)" : String.format(Locale.US, "%.1f gate deg -> position %.4f",
                        Math.max(GATE_MIN_DEG, Math.min(GATE_MAX_DEG, deg)), p));
                tm.addData("Mode", SWING ? String.format(Locale.US, "SWING %.0f <-> %.0f every %.1f s", START_DEG,
                        OPEN_DEG, SWING_EVERY_S) : "HOLD GATE_DEG");
                tm.addData("MANUAL today", "BLOCK %.3f (gate 90)  OPEN %.3f (gate 180)",
                        LR1Config.MANUAL_BLOCKER_BLOCK_POS, LR1Config.BLOCKER_RETRACT_POS);
                tm.addData("PWM", LR1Hardware.pwmState(hw.blocker));
                tm.update();
                sleep(20);
            }
        } finally {
            hw.servoOff(hw.blocker);
        }
    }
}
