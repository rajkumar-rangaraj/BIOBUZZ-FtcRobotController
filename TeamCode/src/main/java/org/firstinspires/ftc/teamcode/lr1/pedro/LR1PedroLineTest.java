package org.firstinspires.ftc.teamcode.lr1.pedro;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * PEDRO_SETUP.md step 5: LR1 drives 48 in forward and back again and again (half of top speed), then holds.
 * Watch the end error on the screen: within ~1 in and ~2 deg after Foresight tuning. B = stop.
 * Needs 5 ft of clear floor in front of the robot.
 */
@TeleOp(name = "LR1 Pedro Line Test", group = "LR1 Pedro Tuning")
public class LR1PedroLineTest extends LinearOpMode {
    public static final double DISTANCE_IN = 48;
    public static final double SPEED_FRACTION = 0.5;

    @Override
    public void runOpMode() {
        Follower follower = LR1PedroConstants.createFollower(hardwareMap);
        Pose start = Pose.zero();
        Pose end = new Pose(DISTANCE_IN, 0, 0);
        telemetry.addLine("LR1 Pedro Line Test: 48 in forward / back, B = stop");
        if (!LR1PedroConstants.FORESIGHT_TUNED) {
            telemetry.addLine("! Foresight NOT tuned yet (START values): stand by with B");
        }
        telemetry.update();
        waitForStart();
        follower.setPose(start);
        follower.update();
        boolean forward = true;
        follower.follow(path(start, end));
        ElapsedTime leg = new ElapsedTime();
        String lastError = "-";
        while (opModeIsActive() && !gamepad1.b) {
            follower.update();
            if (leg.seconds() > 0.3 && !follower.isBusy()) {
                Pose target = forward ? end : start;
                Pose p = follower.pose();
                lastError = String.format("%.2f in, %.1f deg", p.distance(target),
                        Math.toDegrees(p.heading() - target.heading()));
                forward = !forward;
                follower.follow(forward ? path(start, end) : path(end, start));
                leg.reset();
            }
            Pose p = follower.pose();
            telemetry.addData("Last end error", lastError);
            telemetry.addData("Pose", "x %.1f  y %.1f in  h %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.update();
        }
        follower.stop();
        follower.drivetrain.stop();
    }

    private static Path path(Pose a, Pose b) {
        return line(a, b).constant(0).with(LR1PedroConstants.foresightConfig.maxPathSpeed.at(SPEED_FRACTION));
    }
}
