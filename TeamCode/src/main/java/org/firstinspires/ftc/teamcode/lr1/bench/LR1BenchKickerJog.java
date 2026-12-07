package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;

/**
 * Kicker jog (bench, 6 Dec): look at the "dead space" between the indexer and the flywheel by hand. Flywheel OFF.
 * Hold RT = kicker forward (power = how far RT is pressed), hold LT = kicker backward. Y = blocker open / closed
 * (toggle). Hold D-pad up / down = indexer in / out at the shooting feed speed. Releasing everything stops kicker +
 * indexer.
 */
@TeleOp(name = "LR1 Kicker Jog (dead space)", group = "LR1 Bench")
public class LR1BenchKickerJog extends LinearOpMode {
    /** 80 %: the same indexer power as the shooting feed (ManualFeed.feedPower, TeleOpConfig.feedIndexerPower) */
    static final double INDEXER_JOG = 0.8;

    @Override
    public void runOpMode() {
        LR1Hardware hw = new LR1Hardware(hardwareMap);
        try {
            if (hw.blocker != null) {
                hw.blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS);
            }
            while (opModeInInit()) {
                telemetry.addLine("KICKER JOG - flywheel stays OFF. Hands clear of the kicker.");
                telemetry.addLine("RT = kicker fwd, LT = back | Y = blocker open/closed | D-pad up/down = indexer");
                telemetry.addData("kicker", hw.kicker == null ? "NOT CONFIGURED (Continuous Rotation Servo 'kicker')"
                        : "found");
                telemetry.addData("Not configured", hw.missingText());
                telemetry.update();
            }
            boolean open = false, lastY = false;
            while (opModeIsActive()) {
                hw.refresh();
                double k = gamepad1.right_trigger > 0.05 ? gamepad1.right_trigger
                        : gamepad1.left_trigger > 0.05 ? -gamepad1.left_trigger : 0;
                if (hw.kicker != null) {
                    hw.kicker.setPower(k);
                }
                double idx = gamepad1.dpad_up ? INDEXER_JOG : gamepad1.dpad_down ? -INDEXER_JOG : 0;
                LR1Hardware.power(hw.indexer, idx);
                if (gamepad1.y && !lastY) {
                    open = !open;
                }
                lastY = gamepad1.y;
                if (hw.blocker != null) {
                    hw.blocker.setPosition(open ? LR1Config.BLOCKER_RETRACT_POS : LR1Config.BLOCKER_BLOCK_POS);
                }
                telemetry.addData("Kicker power", "%+.2f", k);
                telemetry.addData("Blocker (Y)", open ? "OPEN" : "closed");
                telemetry.addData("Indexer", "%+.2f  ticks %d", idx, hw.indexer == null ? 0
                        : hw.indexer.getCurrentPosition());
                telemetry.update();
            }
        } finally {
            hw.stopAll();
        }
    }
}
