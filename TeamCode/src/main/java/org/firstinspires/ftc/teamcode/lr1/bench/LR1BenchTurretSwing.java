package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Turret;

import java.util.Locale;

/**
 * Turret swing test (11 Dec, coach): 90 deg either side of straight back, SLOWLY. Only the turret moves.
 * INIT: turn the turret by hand onto the alignment mark (straight back), press X (zero). RUN: D-pad left = 90 deg
 * one way (180 - 90 = 90), D-pad right = 90 deg the other way (270), A = back to the mark (180), Y = keep swinging
 * 90 <-> 270, B = stop (power 0). The target moves at SPEED_DEG_S; the normal turret soft limits, current cut-off and
 * encoder watchdog stay on (Turret.seek).
 */
@TeleOp(name = "LR1 Turret Swing 90 (slow)", group = "LR1 Bench")
public class LR1BenchTurretSwing extends LinearOpMode {
    static final double SPEED_DEG_S = 30.0, SWING_DEG = 90.0, KP = 0.01;

    @Override
    public void runOpMode() {
        LR1Hardware hw = new LR1Hardware(hardwareMap);
        Turret turret = new Turret(hw.turret);
        try {
            while (opModeInInit()) {
                hw.refresh();
                if (gamepad1.xWasPressed() || gamepad2.xWasPressed()) {
                    turret.zeroOnMark(hw::refresh);
                }
                telemetry.addLine("TURRET SWING 90 - only the turret moves. Keep hands and cables clear.");
                telemetry.addLine("1. Turn the turret BY HAND onto the alignment mark (straight back). 2. Press X.");
                telemetry.addData("Turret", !turret.present() ? "NOT CONFIGURED" : turret.zeroed()
                        ? String.format(Locale.US, "zeroed, %.1f deg", turret.deg()) : "NOT zeroed - press X on the mark");
                telemetry.addLine("RUN: D-pad L = 90 one way | D-pad R = 90 other way | A = back to mark | Y = swing | B = stop");
                telemetry.update();
            }
            if (isStopRequested()) {
                return;
            }
            ElapsedTime clock = new ElapsedTime();
            double mark = TurretMath.MARK_DEG, goal = mark, cmd = turret.zeroed() ? turret.deg() : mark, lastT = 0;
            boolean active = false, swing = false;
            while (opModeIsActive()) {
                hw.refresh();
                double t = clock.seconds(), dt = Math.min(0.1, t - lastT);
                lastT = t;
                boolean l = gamepad1.dpadLeftWasPressed() | gamepad2.dpadLeftWasPressed();
                boolean r = gamepad1.dpadRightWasPressed() | gamepad2.dpadRightWasPressed();
                boolean a = gamepad1.aWasPressed() | gamepad2.aWasPressed();
                boolean y = gamepad1.yWasPressed() | gamepad2.yWasPressed();
                boolean b = gamepad1.bWasPressed() | gamepad2.bWasPressed();
                if (l || r || a || y) {
                    if (!active) {
                        cmd = turret.zeroed() ? turret.deg() : mark;     // start the ramp where the turret really is
                    }
                    active = true;
                    swing = y;
                    goal = l ? mark - SWING_DEG : r ? mark + SWING_DEG : y ? mark - SWING_DEG : mark;
                }
                if (b) {
                    active = false;
                    swing = false;
                }
                if (swing && Math.abs(cmd - goal) < 0.01) {
                    goal = goal < mark ? mark + SWING_DEG : mark - SWING_DEG;
                }
                double step = SPEED_DEG_S * dt;
                cmd += Math.max(-step, Math.min(step, goal - cmd));
                if (active && turret.zeroed()) {
                    turret.seek(t, cmd, KP, true);
                } else {
                    turret.stop();
                }
                telemetry.addData("Turret", !turret.zeroed() ? "NOT zeroed - restart, put it on the mark, press X in INIT"
                        : String.format(Locale.US, "%.1f deg  (target %.1f -> %.0f)", turret.deg(), cmd, goal));
                telemetry.addData("Mode", !active ? "STOPPED (B)" : swing ? "SWING 90 <-> 270" : "GO TO " + (int) goal);
                telemetry.addData("Power / amps", "%.2f / %.2f", turret.lastPower(), turret.lastAmps());
                telemetry.addData("Fault", turret.guard().fault());
                telemetry.addLine("D-pad L = 90 | D-pad R = 270 | A = 180 (mark) | Y = swing | B = stop");
                telemetry.update();
            }
        } finally {
            turret.stop();
            hw.stopAll();
        }
    }
}
