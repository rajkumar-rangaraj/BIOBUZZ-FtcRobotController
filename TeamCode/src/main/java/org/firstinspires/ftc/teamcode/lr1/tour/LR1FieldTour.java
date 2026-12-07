package org.firstinspires.ftc.teamcode.lr1.tour;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.pedro.LR1PedroConstants;

import java.util.List;

/**
 * LR1 Field Tour (test only, {@link TourPlan}): Pedro drives LR1 over every tile, under the HIVE too, and back home.
 * Shows how well Pedro knows where the robot is: at HOME compare the robot with the start mark.
 *
 * Set-up: field clear except the HIVE and the FLOWERs. Robot BACK against the MIDDLE of our alliance wall, intake
 * facing the HIVE (works on either alliance side). INIT, PLAY. B = STOP at once. A = go on after a stop / pause.
 */
@TeleOp(name = "LR1 Field Tour (every tile)", group = "LR1 Test")
public class LR1FieldTour extends LinearOpMode {
    public static final double SPEED = 0.30;           // fraction of the tuned top speed
    public static final double PAUSE_S = 0.7;          // at each tile (look at the tile lines)
    public static final double STUCK_S = 2.0, STUCK_MOVE_IN = 1.0;

    private enum State { DRIVING, PAUSE, DONE, STOPPED, STUCK }

    @Override
    public void runOpMode() {
        LR1Hardware hw = new LR1Hardware(hardwareMap);
        Follower follower = null;
        String err = null;
        try {
            follower = LR1PedroConstants.createFollower(hardwareMap);
        } catch (RuntimeException e) {
            err = e.getMessage();
        }
        List<TourPlan.Stop> plan = TourPlan.plan();
        String routeProblem = TourPlan.pathProblem(plan);
        while (opModeInInit()) {
            telemetry.addLine("LR1 FIELD TOUR - " + plan.size() + " stops, 36 tiles, under the HIVE too");
            telemetry.addLine("Robot BACK against the MIDDLE of our alliance wall, intake facing the HIVE");
            telemetry.addLine("Field clear except the HIVE + FLOWERs. B = STOP at once");
            if (err != null) {
                telemetry.addLine("!! Pedro could not start: " + err);
            }
            if (!LR1PedroConstants.FORESIGHT_TUNED) {
                telemetry.addLine("!! Pedro NOT TUNED: will not drive");
            }
            if (routeProblem != null) {
                telemetry.addLine("!! ROUTE PROBLEM: " + routeProblem);
            }
            telemetry.addData("Pinpoint", hw.pinpoint == null ? "MISSING" : hw.pinpoint.getDeviceStatus());
            telemetry.addData("Battery", "%.2f V", hw.volts());
            telemetry.update();
        }
        if (isStopRequested() || follower == null || !LR1PedroConstants.FORESIGHT_TUNED || routeProblem != null) {
            return;
        }

        follower.setPose(pedro(TourPlan.startX(), TourPlan.startY()));
        CsvLog trace = new CsvLog("tourtrace", "t", "stop", "state", "busy", "x", "y", "headingDeg", "vx", "vy",
                "fl", "bl", "fr", "br", "volts");
        CsvLog log = new CsvLog("tour", "t", "stop", "label", "targetX", "targetY", "x", "y", "headingDeg", "errIn",
                "state");
        ElapsedTime clock = new ElapsedTime(), legT = new ElapsedTime(), moveT = new ElapsedTime();
        int i = 0;
        State state = State.DRIVING;
        boolean started = false;
        double lastX = TourPlan.startX(), lastY = TourPlan.startY(), worstErr = 0;
        String worstAt = "";
        double traceT = 0, traceX = TourPlan.startX(), traceY = TourPlan.startY();
        int loopN = 0;
        try {
            while (opModeIsActive()) {
                hw.refresh();
                follower.update();
                Pose p = follower.pose();
                double x = p.x() - 72, y = p.y() - 72, h = Math.toDegrees(p.heading());
                TourPlan.Stop s = plan.get(Math.min(i, plan.size() - 1));
                double errIn = Math.hypot(x - s.x, y - s.y);

                if (gamepad1.b && state != State.STOPPED && state != State.DONE) {
                    state = State.STOPPED;
                    stop(follower, hw);
                }
                boolean pinpointOk = hw.pinpoint != null
                        && hw.pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                        && Double.isFinite(x) && Double.isFinite(y);
                if (!pinpointOk && (state == State.DRIVING || state == State.PAUSE)) {
                    state = State.STOPPED;                       // never drive blind
                    stop(follower, hw);
                    log.row(clock.seconds(), i, s.label, s.x, s.y, x, y, h, errIn, "PINPOINT NOT READY");
                }
                switch (state) {
                    case DRIVING:
                        if (!started) {
                            // hold heading 0 the short way (the pose heading may read 359 deg, not -1)
                            double h0 = p.heading(), d = Math.IEEEremainder(0 - h0, 2 * Math.PI);
                            follower.follow(line(p, pedro(s.x, s.y)).linear(h0, h0 + d)
                                    .with(LR1PedroConstants.foresightConfig.maxPathSpeed.at(SPEED)));
                            started = true;
                            legT.reset();
                            moveT.reset();
                            lastX = x;
                            lastY = y;
                        } else if (legT.seconds() > 0.3 && !follower.isBusy()) {
                            started = false;
                            log.row(clock.seconds(), i, s.label, s.x, s.y, x, y, h, errIn, "ARRIVED");
                            if (s.tile && errIn > worstErr) {
                                worstErr = errIn;
                                worstAt = s.label;
                            }
                            if (i == plan.size() - 1) {
                                state = State.DONE;
                                stop(follower, hw);
                            } else {
                                state = s.tile ? State.PAUSE : State.DRIVING;
                                legT.reset();
                                i++;
                            }
                        } else if (Math.hypot(x - lastX, y - lastY) > STUCK_MOVE_IN) {
                            lastX = x;
                            lastY = y;
                            moveT.reset();
                        } else if (moveT.seconds() > STUCK_S) {
                            state = State.STUCK;
                            stop(follower, hw);
                            log.row(clock.seconds(), i, s.label, s.x, s.y, x, y, h, errIn, "STUCK");
                        }
                        break;
                    case PAUSE:
                        if (legT.seconds() > PAUSE_S) {
                            state = State.DRIVING;
                        }
                        break;
                    case STUCK:
                    case STOPPED:
                        if (gamepad1.a) {                        // go on from where it is now
                            state = State.DRIVING;
                            started = false;
                        }
                        break;
                    default:
                        break;
                }

                telemetry.addData("State", "%s  stop %d/%d", state, Math.min(i + 1, plan.size()), plan.size());
                telemetry.addData("Going to", s);
                telemetry.addData("Pedro pose", "%.1f, %.1f in  %.1f deg", x, y, h);
                telemetry.addData("Pinpoint", pinpointOk ? "READY" : "NOT READY - stopped");
                telemetry.addData("Worst tile error", "%.1f in (%s)", worstErr, worstAt);
                if (state == State.STUCK) {
                    telemetry.addLine("!! STUCK (did not move 1 in in 2 s). Clear it, then A = go on");
                } else if (state == State.STOPPED) {
                    telemetry.addLine("STOPPED (B). A = go on");
                } else if (state == State.DONE) {
                    telemetry.addLine("HOME. The back should be " + TourPlan.HOME_GAP_IN + " in off the wall,");
                    telemetry.addLine("centred on the start mark, square to the wall.");
                    telemetry.addData("Pedro thinks", "back %.1f in off the wall, %.1f in sideways, %.1f deg",
                            x - TourPlan.REAR_IN + TourPlan.WALL, y, h);
                    telemetry.addLine("Measure the real gap + offset: the difference = Pedro's drift");
                }
                telemetry.update();
                double now = clock.seconds(), dt = now - traceT;
                if (dt > 0) {
                    trace.row(now, i, state, follower.isBusy(), x, y, h, (x - traceX) / dt, (y - traceY) / dt,
                            hw.fl == null ? 0 : hw.fl.getPower(), hw.bl == null ? 0 : hw.bl.getPower(),
                            hw.fr == null ? 0 : hw.fr.getPower(), hw.br == null ? 0 : hw.br.getPower(),
                            loopN++ % 20 == 0 ? hw.volts() : Double.NaN);
                }
                traceT = now;
                traceX = x;
                traceY = y;
            }
        } finally {
            stop(follower, hw);
            log.close();
            trace.close();
        }
    }

    private static void stop(Follower f, LR1Hardware hw) {
        f.stop();
        f.drivetrain.stop();
        for (DcMotorEx m : new DcMotorEx[]{hw.fl, hw.bl, hw.fr, hw.br}) {
            LR1Hardware.power(m, 0);
        }
    }

    private static Pose pedro(double x, double y) {
        return new Pose(x + 72, y + 72, 0);
    }
}
