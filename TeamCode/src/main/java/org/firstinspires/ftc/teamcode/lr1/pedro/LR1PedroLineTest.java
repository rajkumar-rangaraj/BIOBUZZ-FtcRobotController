package org.firstinspires.ftc.teamcode.lr1.pedro;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.lr1.localization.PoseSession;

/*
 * PEDRO_SETUP.md step 5: LR1 drives 48 in forward and back again and again (half of top speed), then holds.
 * Watch the end error on the screen: within ~1 in and ~2 deg after Foresight tuning. B = stop.
 * Needs 5 ft of clear floor in front of the robot. While LR1PedroConstants.FORESIGHT_TUNED is false it only drives
 * after an explicit confirmation in INIT (hold LB + RB, press Y).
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
        boolean confirmed = LR1PedroConstants.FORESIGHT_TUNED;
        while (opModeInInit()) {
            if (!LR1PedroConstants.FORESIGHT_TUNED) {
                boolean y = gamepad1.yWasPressed();         // read every loop: an old Y press must not count
                if (gamepad1.left_bumper && gamepad1.right_bumper && y) {
                    confirmed = true;
                    gamepad1.rumble(300);
                }
                telemetry.addLine("LR1 Pedro Line Test: 48 in forward / back, B = stop");
                telemetry.addLine("! Foresight NOT tuned yet (START values = BIOBUZZ numbers): the robot may overshoot");
                telemetry.addLine(confirmed ? "CONFIRMED: it will drive on PLAY - stand by with B"
                        : "To drive anyway: 5 ft clear, HOLD LB + RB and press Y. Otherwise it will NOT move.");
            } else {
                telemetry.addLine("LR1 Pedro Line Test: 48 in forward / back, B = stop");
            }
            telemetry.update();
            sleep(20);
        }
        if (!confirmed) {
            while (opModeIsActive()) {
                telemetry.addLine("NOT DRIVING: Foresight not tuned and not confirmed (LB + RB + Y in INIT)");
                telemetry.update();
                sleep(100);
            }
            follower.stop();
            follower.drivetrain.stop();
            return;
        }
        if (!opModeIsActive()) {
            return;
        }
        follower.setPose(start);
        PoseSession.invalidate("LR1 Pedro Line Test reset the Pinpoint pose");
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
