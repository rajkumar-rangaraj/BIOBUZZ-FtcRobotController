package org.firstinspires.ftc.teamcode.lr1.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.lr1.localization.PoseSession;

/*
 * PEDRO_SETUP.md step 3: drive LR1 with the sticks (Pedro manual drive, robot-centric) and watch the Pedro pose.
 * Drive 1 tile forward: x +24 in; strafe 1 tile left: y +24 in; turn left: heading up. X = pose back to (0, 0, 0).
 */
@TeleOp(name = "LR1 Pedro Localization Test", group = "LR1 Pedro Tuning")
public class LR1PedroLocalizationTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Follower follower = LR1PedroConstants.createFollower(hardwareMap);
        follower.setPose(Pose.zero());
        PoseSession.invalidate("LR1 Pedro Localization Test reset the Pinpoint pose");
        telemetry.addLine("LR1 Pedro Localization Test: sticks drive (half speed), X = zero the pose");
        telemetry.update();
        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.xWasPressed()) {
                follower.setPose(Pose.zero());
                PoseSession.invalidate("LR1 Pedro Localization Test reset the Pinpoint pose");
            }
            follower.manual(-gamepad1.left_stick_y * 0.5, -gamepad1.left_stick_x * 0.5, -gamepad1.right_stick_x * 0.5);
            follower.update();
            Pose p = follower.pose();
            telemetry.addData("x (in, forward +)", "%.2f", p.x());
            telemetry.addData("y (in, left +)", "%.2f", p.y());
            telemetry.addData("heading (deg, CCW +)", "%.1f", Math.toDegrees(p.heading()));
            telemetry.update();
        }
        follower.stop();
        follower.drivetrain.stop();
    }
}
