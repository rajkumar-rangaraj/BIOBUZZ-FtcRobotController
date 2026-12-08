package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;

/**
 * Scoop jog (bench, 6 Dec "the servo does not bring the scoop down"): find where the scoop really stops and whether
 * the servo has the strength. Only the scoop moves. D-pad up / down = position +- 0.01, RB / LB = +- 0.001 (8 Dec:
 * the fine step finds the scoop TOUCH point - BioBuzzBot2 docs/SCOOP_LIFT_PROPOSAL.md) (PWM on; hold = repeat),
 * A = go to DEPLOY, Y = go to STOW, B = PWM OFF (limp). The screen shows the commanded position, the configured
 * STOW / DEPLOY values, the PWM state, the port the configuration put 'scoop' on and the time since the last command
 * (watch the scoop: when it stops, that time + 0.15 s is LR1Config.SCOOP_PWM_OFF_S). Gamepad 1 or 2.
 */
@TeleOp(name = "LR1 Scoop Jog", group = "LR1 Bench")
public class LR1BenchScoopJog extends LinearOpMode {
    static final double STEP = 0.01, FINE_STEP = 0.001, REPEAT_AFTER_S = 0.5, REPEAT_EVERY_S = 0.1;

    /**
     * One jog step from {@code from}: D-pad up / down = +- {@link #STEP}, RB / LB = +- {@link #FINE_STEP}, clipped to
     * 0..1 and rounded to the 0.001 grid; NaN = no (or conflicting) jog button.
     */
    static double jog(double from, boolean up, boolean down, boolean fineUp, boolean fineDown) {
        double d = up != down ? (up ? STEP : -STEP) : fineUp != fineDown ? (fineUp ? FINE_STEP : -FINE_STEP) : 0;
        if (d == 0) {
            return Double.NaN;
        }
        return Math.round(Range.clip(from + d, 0, 1) * 1000) / 1000.0;
    }

    @Override
    public void runOpMode() {
        LR1Hardware hw = new LR1Hardware(hardwareMap);
        try {
            while (opModeInInit()) {
                telemetry.addLine("SCOOP JOG - the scoop swings ~170 deg: hands clear.");
                telemetry.addLine("D-pad up/down = +-0.01 | RB/LB = +-0.001 (fine) | A = DEPLOY | Y = STOW | B = PWM OFF");
                telemetry.addData("scoop", hw.scoop == null ? "NOT CONFIGURED (Servo 'scoop')"
                        : "on " + LR1Hardware.where(hw.scoop) + " (wired: Expansion Hub servo 3)");
                telemetry.addData("Not configured", hw.missingText());
                telemetry.update();
            }
            double pos = Double.NaN, cmdT = Double.NaN, heldSince = Double.NaN, lastStepT = 0;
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
                        double from = Double.isNaN(pos) ? LR1Config.SCOOP_STOW_POS : pos;
                        target = jog(from, up, down, fineUp, fineDown);
                        lastStepT = t;
                    }
                } else {
                    heldSince = Double.NaN;
                }
                if (a && !lastA) {
                    target = LR1Config.SCOOP_DEPLOY_POS;
                }
                if (y && !lastY) {
                    target = LR1Config.SCOOP_STOW_POS;
                }
                if (!Double.isNaN(target) && hw.scoop != null) {
                    pos = target;
                    hw.servoTo(hw.scoop, pos);
                    cmdT = t;
                }
                if (b && !lastB) {
                    hw.servoOff(hw.scoop);
                }
                lastA = a;
                lastY = y;
                lastB = b;

                telemetry.addData("Scoop", hw.scoop == null ? "NOT CONFIGURED" : LR1Hardware.where(hw.scoop));
                telemetry.addData("Position", Double.isNaN(pos) ? "not commanded yet" : String.format(
                        java.util.Locale.US, "%.3f (= %.1f deg of %.0f)", pos, pos * LR1Config.SERVO_RANGE_DEG,
                        LR1Config.SERVO_RANGE_DEG));
                telemetry.addData("PWM", LR1Hardware.pwmState(hw.scoop));
                telemetry.addData("Since the last command", Double.isNaN(cmdT) ? "-" : String.format(
                        java.util.Locale.US, "%.2f s", t - cmdT));
                telemetry.addData("Configured", "STOW %.2f   DEPLOY %.2f   PWM off %.2f s after DEPLOY",
                        LR1Config.SCOOP_STOW_POS, LR1Config.SCOOP_DEPLOY_POS, LR1Config.SCOOP_PWM_OFF_S);
                telemetry.addData("PWM range", "%.0f .. %.0f us", LR1Config.GOBILDA_PWM_MIN_US,
                        LR1Config.GOBILDA_PWM_MAX_US);
                telemetry.addLine("D-pad up/down +-0.01 | RB/LB +-0.001 | A DEPLOY | Y STOW | B PWM OFF");
                telemetry.update();
            }
        } finally {
            hw.servoOff(hw.scoop);                         // scoop only: nothing else was touched here
        }
    }
}
