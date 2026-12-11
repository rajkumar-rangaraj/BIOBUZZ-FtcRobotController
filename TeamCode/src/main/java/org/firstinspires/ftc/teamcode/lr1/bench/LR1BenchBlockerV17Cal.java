package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;

import java.util.Locale;

/**
 * v17 blocker calibration (bench, NO BALLS in the robot, kicker off): jog the blocker servo to find the servo positions
 * of crank 19 deg (BLOCK) and of the fitted spacer's RETRACT (150 / 156 / 162 deg), then set LR1Config
 * BLOCKER_V17_POS_AT_0_DEG / BLOCKER_V17_POS_PER_DEG from the two readings (shown on the screen). Only the blocker
 * moves. D-pad up / down = +- 0.01, RB / LB = +- 0.001 (hold = repeat), A = the configured BLOCK, Y = the configured
 * RETRACT (both from the CURRENT calibration), X = remember this position as BLOCK, BACK = remember it as RETRACT,
 * B = PWM OFF (limp). The jog is NOT clamped (it is the tool that finds the range) - the screen warns outside it.
 * Review O2: with BLOCKER_V17 = false (v12.1 crank fitted) the servo is NEVER moved ("set BLOCKER_V17 = true after
 * fitting v17"); with it on the first jog starts from the configured BLOCK; A / Y are refused while the calibration is
 * still the placeholder. Gamepad 1 or 2.
 */
@Disabled // 11 Dec OpMode cleanup: v17 blocker not fitted (BLOCKER_V17 false) - re-enable when it is
@TeleOp(name = "LR1 Blocker v17 Cal", group = "LR1 Bench")
public class LR1BenchBlockerV17Cal extends LinearOpMode {
    @Override
    public void runOpMode() {
        if (!LR1Config.BLOCKER_V17) {
            // review G12: the v12.1 crank is fitted - no hardware object, no device write: telemetry only
            while (opModeInInit() || opModeIsActive()) {
                telemetry.addLine("LR1 Blocker v17 Cal: BLOCKER_V17 = false - nothing is moved here.");
                telemetry.addLine("Set BLOCKER_V17 = true (LR1Config) after fitting the v17 blocker, then run this again.");
                telemetry.update();
                sleep(50);
            }
            return;
        }
        LR1Hardware hw = new LR1Hardware(hardwareMap);
        try {
            if (hw.kicker != null) {
                hw.kicker.setPower(0);
            }
            while (opModeInInit()) {
                telemetry.addLine("BLOCKER v17 CAL - NO BALLS in the robot, hands clear of the blocker.");
                telemetry.addLine("D-pad +-0.01 | RB/LB +-0.001 | A BLOCK | Y RETRACT | X = this is BLOCK | BACK = this"
                        + " is RETRACT | B PWM OFF");
                telemetry.addData("blocker", hw.blocker == null ? "NOT CONFIGURED (Servo 'blocker')"
                        : "on " + LR1Hardware.where(hw.blocker));
                telemetry.addData("Spacer", "%s %s: RETRACT %.0f deg", LR1Config.BLOCKER_V17_SPACER,
                        LR1Config.BLOCKER_V17_SPACER.part, LR1Config.BLOCKER_V17_SPACER.retractDeg);
                telemetry.addData("BLOCKER_V17", LR1Config.BLOCKER_V17);
                telemetry.update();
            }
            String lastRefusal = "";
            double pos = Double.NaN, heldSince = Double.NaN, lastStepT = 0, blockAt = Double.NaN, retractAt = Double.NaN;
            boolean lastA = false, lastY = false, lastB = false, lastX = false, lastBack = false;
            double lo = Math.min(LR1Config.BLOCKER_V17_BLOCK_POS, LR1Config.BLOCKER_V17_RETRACT_POS);
            double hi = Math.max(LR1Config.BLOCKER_V17_BLOCK_POS, LR1Config.BLOCKER_V17_RETRACT_POS);
            com.qualcomm.robotcore.util.ElapsedTime clock = new com.qualcomm.robotcore.util.ElapsedTime();
            while (opModeIsActive()) {
                double t = clock.seconds();
                boolean up = gamepad1.dpad_up || gamepad2.dpad_up, down = gamepad1.dpad_down || gamepad2.dpad_down;
                boolean fineUp = gamepad1.right_bumper || gamepad2.right_bumper;
                boolean fineDown = gamepad1.left_bumper || gamepad2.left_bumper;
                boolean a = gamepad1.a || gamepad2.a, y = gamepad1.y || gamepad2.y, b = gamepad1.b || gamepad2.b;
                boolean x = gamepad1.x || gamepad2.x, back = gamepad1.back || gamepad2.back;
                double target = Double.NaN;
                if (up != down || fineUp != fineDown) {
                    boolean first = Double.isNaN(heldSince);
                    if (first) {
                        heldSince = t;
                    }
                    if (first || (t - heldSince >= LR1BenchScoopJog.REPEAT_AFTER_S
                            && t - lastStepT >= LR1BenchScoopJog.REPEAT_EVERY_S)) {
                        double from = Double.isNaN(pos) ? LR1Config.BLOCKER_V17_BLOCK_POS : pos;
                        target = LR1BenchScoopJog.jog(from, up, down, fineUp, fineDown);
                        lastStepT = t;
                    }
                } else {
                    heldSince = Double.NaN;
                }
                String refused = null;
                if ((a && !lastA) || (y && !lastY)) {
                    refused = gotoRefusal();
                    if (refused == null) {
                        target = a && !lastA ? LR1Config.BLOCKER_V17_BLOCK_POS : LR1Config.BLOCKER_V17_RETRACT_POS;
                    } else {
                        lastRefusal = refused;
                    }
                }
                if (!LR1Config.BLOCKER_V17) {
                    target = Double.NaN;                    // v12.1 crank fitted: never move it from here
                }
                if (!Double.isNaN(target) && hw.blocker != null) {
                    pos = target;
                    LR1Hardware.pwm(hw.blocker, true);
                    hw.blocker.setPosition(pos);
                }
                if (b && !lastB) {
                    LR1Hardware.pwm(hw.blocker, false);
                }
                if (x && !lastX && !Double.isNaN(pos)) {
                    blockAt = pos;
                }
                if (back && !lastBack && !Double.isNaN(pos)) {
                    retractAt = pos;
                }
                lastA = a;
                lastY = y;
                lastB = b;
                lastX = x;
                lastBack = back;

                if (!LR1Config.BLOCKER_V17) {
                    telemetry.addLine("!! BLOCKER_V17 = false: this OpMode does NOT move the servo - set BLOCKER_V17 ="
                            + " true (LR1Config) after fitting the v17 blocker");
                }
                if (!lastRefusal.isEmpty()) {
                    telemetry.addLine("!! " + lastRefusal);
                }
                telemetry.addData("Position", Double.isNaN(pos) ? "not commanded yet" : String.format(Locale.US,
                        "%.3f  (= %.1f crank deg by the CURRENT calibration)%s", pos,
                        (pos - LR1Config.BLOCKER_V17_POS_AT_0_DEG) / LR1Config.BLOCKER_V17_POS_PER_DEG,
                        pos < lo - 1e-9 || pos > hi + 1e-9 ? "  !! OUTSIDE the configured BLOCK..RETRACT" : ""));
                telemetry.addData("PWM", LR1Hardware.pwmState(hw.blocker));
                telemetry.addData("Configured", "BLOCK %.3f (%.0f deg)   RETRACT %.3f (%s %.0f deg)",
                        LR1Config.BLOCKER_V17_BLOCK_POS, LR1Config.BLOCKER_V17_BLOCK_DEG,
                        LR1Config.BLOCKER_V17_RETRACT_POS, LR1Config.BLOCKER_V17_SPACER,
                        LR1Config.BLOCKER_V17_SPACER.retractDeg);
                telemetry.addData("Marked", "BLOCK %s   RETRACT %s", Double.isNaN(blockAt) ? "-"
                        : String.format(Locale.US, "%.3f", blockAt), Double.isNaN(retractAt) ? "-"
                        : String.format(Locale.US, "%.3f", retractAt));
                double[] cal = calibration(blockAt, retractAt);
                if (cal != null) {
                    telemetry.addLine(String.format(Locale.US, "-> LR1Config: BLOCKER_V17_POS_AT_0_DEG = %.5f, "
                            + "BLOCKER_V17_POS_PER_DEG = %.6f", cal[0], cal[1]));
                }
                telemetry.addLine("D-pad +-0.01 | RB/LB +-0.001 | A BLOCK | Y RETRACT | X mark BLOCK | BACK mark RETRACT"
                        + " | B PWM OFF");
                telemetry.update();
            }
        } finally {
            LR1Hardware.pwm(hw.blocker, false);            // blocker only: nothing else was moved here
        }
    }

    /** why A / Y (go to the configured BLOCK / RETRACT) are refused now (null = allowed) */
    static String gotoRefusal() {
        if (!LR1Config.BLOCKER_V17) {
            return "BLOCKER_V17 = false: no servo moves (set it true after fitting v17)";
        }
        if (LR1Config.blockerV17Placeholder()) {
            return "A / Y refused: the calibration is still the PLACEHOLDER - jog, mark X / BACK, set LR1Config first";
        }
        return null;
    }

    /**
     * The two marked positions (crank at BLOCK_DEG and at the fitted spacer's RETRACT) -> {POS_AT_0_DEG,
     * POS_PER_DEG}; null = not both marked / equal.
     */
    static double[] calibration(double blockPos, double retractPos) {
        double d = LR1Config.BLOCKER_V17_SPACER.retractDeg - LR1Config.BLOCKER_V17_BLOCK_DEG;
        if (!Double.isFinite(blockPos) || !Double.isFinite(retractPos) || Math.abs(retractPos - blockPos) < 1e-6) {
            return null;
        }
        double perDeg = (retractPos - blockPos) / d;
        return new double[]{blockPos - LR1Config.BLOCKER_V17_BLOCK_DEG * perDeg, perDeg};
    }
}
