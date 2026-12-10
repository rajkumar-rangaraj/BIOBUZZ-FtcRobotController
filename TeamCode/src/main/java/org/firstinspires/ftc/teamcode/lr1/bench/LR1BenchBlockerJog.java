package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;

/**
 * Blocker jog (bench, 8 Dec: first fit of the v17 blocker). Only the blocker servo moves; nothing moves until a
 * button is pressed. The first jog starts from {@link LR1Config#BLOCKER_BLOCK_POS} (today's BLOCK). D-pad up / down =
 * position +- 0.01, RB / LB = +- 0.001 (hold = repeat), A = mark BLOCK here, Y = mark RETRACT here, B = PWM OFF
 * (limp). Works with BLOCKER_V17 off or on. Reuses {@link LR1BenchScoopJog#jog}. Gamepad 1 or 2.
 */
@TeleOp(name = "LR1 Blocker Jog (port 5)", group = "LR1 Bench")
public class LR1BenchBlockerJog extends LinearOpMode {
    static final double REPEAT_AFTER_S = 0.5, REPEAT_EVERY_S = 0.1;

    @Override
    public void runOpMode() {
        LR1Hardware hw = new LR1Hardware(hardwareMap);
        try {
            while (opModeInInit()) {
                telemetry.addLine("BLOCKER JOG - only the blocker moves. Fingers away from the pin and crank.");
                telemetry.addLine("Nothing moves until a button. First press starts from BLOCK "
                        + String.format(java.util.Locale.US, "%.3f", LR1Config.BLOCKER_BLOCK_POS));
                telemetry.addLine("D-pad up/down = +-0.01 | RB/LB = +-0.001 | A = mark BLOCK | Y = mark RETRACT | B = LIMP");
                telemetry.addData("blocker", hw.blocker == null ? "NOT CONFIGURED (Servo 'blocker')"
                        : "on " + LR1Hardware.where(hw.blocker) + " (wired: Control Hub servo 5)");
                telemetry.addData("Not configured", hw.missingText());
                telemetry.update();
            }
            double pos = Double.NaN, heldSince = Double.NaN, lastStepT = 0, markBlock = Double.NaN, markRetract = Double.NaN;
            boolean lastA = false, lastY = false, lastB = false;
            ElapsedTime clock = new ElapsedTime();
            while (opModeIsActive()) {
                double t = clock.seconds();
                boolean up = gamepad1.dpad_up || gamepad2.dpad_up, down = gamepad1.dpad_down || gamepad2.dpad_down;
                boolean fineUp = gamepad1.right_bumper || gamepad2.right_bumper;
                boolean fineDown = gamepad1.left_bumper || gamepad2.left_bumper;
                boolean a = gamepad1.a || gamepad2.a, y = gamepad1.y || gamepad2.y, b = gamepad1.b || gamepad2.b;
                double target = Double.NaN;
                if (up != down || fineUp != fineDown) {
                    boolean first = Double.isNaN(heldSince);
                    if (first) {
                        heldSince = t;
                    }
                    if (first || (t - heldSince >= REPEAT_AFTER_S && t - lastStepT >= REPEAT_EVERY_S)) {
                        double from = Double.isNaN(pos) ? LR1Config.BLOCKER_BLOCK_POS : pos;
                        target = LR1BenchScoopJog.jog(from, up, down, fineUp, fineDown);
                        lastStepT = t;
                    }
                } else {
                    heldSince = Double.NaN;
                }
                if (!Double.isNaN(target) && hw.blocker != null) {
                    pos = target;
                    hw.servoTo(hw.blocker, pos);
                }
                if (a && !lastA && !Double.isNaN(pos)) {
                    markBlock = pos;
                }
                if (y && !lastY && !Double.isNaN(pos)) {
                    markRetract = pos;
                }
                if (b && !lastB) {
                    hw.servoOff(hw.blocker);
                }
                lastA = a;
                lastY = y;
                lastB = b;

                telemetry.addData("Blocker", hw.blocker == null ? "NOT CONFIGURED" : LR1Hardware.where(hw.blocker));
                telemetry.addData("Position", Double.isNaN(pos) ? "not commanded yet" : String.format(
                        java.util.Locale.US, "%.3f (= %.1f deg of %.0f)", pos, pos * LR1Config.SERVO_RANGE_DEG,
                        LR1Config.SERVO_RANGE_DEG));
                telemetry.addData("PWM", LR1Hardware.pwmState(hw.blocker));
                telemetry.addData("Marked BLOCK", Double.isNaN(markBlock) ? "-" : String.format(java.util.Locale.US, "%.3f", markBlock));
                telemetry.addData("Marked RETRACT", Double.isNaN(markRetract) ? "-" : String.format(java.util.Locale.US, "%.3f", markRetract));
                telemetry.addData("Code today", "BLOCK (LOCK) %.3f = %.0f deg   RETRACT (UNLOCK) %.3f = %.0f deg",
                        LR1Config.BLOCKER_BLOCK_POS, LR1Config.BLOCKER_BLOCK_POS * LR1Config.SERVO_RANGE_DEG,
                        LR1Config.BLOCKER_RETRACT_POS, LR1Config.BLOCKER_RETRACT_POS * LR1Config.SERVO_RANGE_DEG);
                telemetry.addLine("D-pad +-0.01 | RB/LB +-0.001 | A mark BLOCK | Y mark RETRACT | B LIMP");
                telemetry.update();
            }
        } finally {
            hw.servoOff(hw.blocker);                       // blocker only: nothing else was touched here
        }
    }
}
