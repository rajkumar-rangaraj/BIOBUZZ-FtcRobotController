package org.firstinspires.ftc.teamcode.lr1.tour;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.algorithm.Foresight;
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
import java.util.Map;
import org.firstinspires.ftc.teamcode.lr1.localization.PoseSession;

/**
 * LR1 Field Tour (test only, {@link TourPlan}): Pedro drives LR1 over every tile, under the HIVE too, and back home.
 * Shows how well Pedro knows where the robot is: at HOME compare the robot with the start mark.
 *
 * Set-up: field clear except the HIVE and the FLOWERs. Robot BACK against our alliance wall, CENTRED on the tile just LEFT of the middle seam (seen from the driver station), intake
 * facing the HIVE (works on either alliance side). INIT, PLAY. B = STOP at once. A = go on after a stop / pause.
 */
@TeleOp(name = "LR1 Field Tour (every tile)", group = "LR1 Test")
public class LR1FieldTour extends LinearOpMode {
    public static final double SPEED = 0.30;           // fraction of the tuned top speed
    public static final double PAUSE_S = 0.7;          // at each tile (look at the tile lines)
    /**
     * STUCK = not 1 in closer to the stop for 4 s (6 Dec: 1 in in 2 s from a standstill called a slow robot stuck).
     * Within 3 in of the stop, 1.5 s without getting closer = SHORT: taken as reached (Pedro's braking ran out of push).
     */
    public static final double STUCK_S = 4.0, SHORT_S = 1.5, PROGRESS_IN = 1.0, NEAR_END_IN = 3.0;

    /**
     * 9 Dec: a stop counts as reached only within {@link LegWatch#arriveTolIn} of it (half the leg: >= ARRIVE_MIN_IN,
     * <= NEAR_END_IN), so the short line-ups and HOME are really driven; a leg that ends further off is driven again up
     * to {@link #LEG_RETRIES} times per route stop (the budget resets only when the tour moves on, or on A), then STUCK
     */
    public static final double ARRIVE_MIN_IN = 0.75;
    public static final int LEG_RETRIES = 2;

    /** tries to get back onto the planned route before a stop counts as BLOCKED */
    public static final int MAX_RECOVERIES = 2;

    /** a TURN in place (back to heading 0 before a move) must finish within this */
    public static final double TURN_S = 3.0;

    private enum State { DRIVING, TURNING, PAUSE, DONE, STOPPED, STUCK, BLOCKED }

    @Override
    public void runOpMode() {
        // LR1Hardware FIRST, Pedro LAST: Pedro's motor settings (FLOAT, run mode) must be the last ones written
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
            telemetry.addLine("Every move: tile MIDDLE to tile MIDDLE (round the FLOWERs, never along a seam)");
            telemetry.addLine("Robot BACK against our alliance wall, CENTRED on the tile just LEFT of the middle seam (seen from the driver station), intake facing the HIVE");
            telemetry.addLine("Field clear except the HIVE + FLOWERs. B = STOP at once");
            telemetry.addLine("Scoop IN (stowed) - the tour drives under the HIVE");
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

        // again after INIT: nothing may have left the drive on LR1Hardware's raw power (RUN_WITHOUT_ENCODER)
        LR1PedroConstants.setDriveRunMode(hardwareMap, LR1PedroConstants.DRIVE_RUN_MODE);
        follower.setPose(pedro(TourPlan.startX(), TourPlan.startY()));
        PoseSession.invalidate("LR1 Field Tour reset the Pinpoint pose");
        CsvLog trace = new CsvLog("tourtrace", "t", "stop", "state", "busy", "x", "y", "headingDeg", "vx", "vy",
                "fl", "bl", "fr", "br", "volts", "pedroFwd", "pedroStrafe", "pedroTurn", "targetVel", "braking",
                "remainingIn");
        CsvLog log = new CsvLog("tour", "t", "stop", "label", "targetX", "targetY", "x", "y", "headingDeg", "errIn",
                "state", "legS", "legIn", "avgInS", "speedFraction");
        ElapsedTime clock = new ElapsedTime(), legT = new ElapsedTime();
        LegWatch watch = new LegWatch(STUCK_S, SHORT_S, PROGRESS_IN, NEAR_END_IN);
        int i = 0;
        State state = State.DRIVING;
        boolean started = false;
        double legX = TourPlan.startX(), legY = TourPlan.startY(), legFraction = SPEED, worstErr = 0;
        String worstAt = "", blockedWhy = "";
        TourPlan.Stop target = plan.get(0);
        int targetIdx = 0, recoveries = 0, legRetries = 0;
        String stuckWhy = "";
        boolean recovering = false, aWas = gamepad1.a;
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
                // A resumes only on a fresh press: holding it through a STOP / STUCK / BLOCKED does nothing
                boolean aPress = gamepad1.a && !aWas && !gamepad1.b;       // 8 Dec bug bash (BB08 #8): B wins over A
                aWas = gamepad1.a;

                if (gamepad1.b && state != State.STOPPED && state != State.DONE) {
                    state = State.STOPPED;
                    stop(follower, hw);
                }
                boolean pinpointOk = hw.pinpoint != null
                        && hw.pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                        && Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(p.heading());
                if (!pinpointOk && (state == State.DRIVING || state == State.TURNING || state == State.PAUSE)) {
                    state = State.STOPPED;                       // never drive blind
                    stop(follower, hw);
                    log.row(clock.seconds(), i, s.label, s.x, s.y, x, y, h, errIn, "PINPOINT NOT READY");
                }
                switch (state) {
                    case DRIVING:
                        if (!started) {
                            TourPlan.Move m = TourPlan.nextMove(plan, i, x, y, p.heading());
                            if (m.kind == TourPlan.Kind.BLOCKED || (m.recovery() && recoveries >= MAX_RECOVERIES)) {
                                state = State.BLOCKED;           // never drive a move the planner did not check
                                blockedWhy = m.blocked != null ? m.blocked : "could not get back onto the route";
                                stop(follower, hw);
                                log.row(clock.seconds(), i, s.label, s.x, s.y, x, y, h, errIn, "BLOCKED");
                                break;
                            }
                            recovering = m.recovery();
                            if (recovering) {
                                recoveries++;                    // budget per route stop: reset only when i moves on / A
                            }
                            if (m.kind == TourPlan.Kind.TURN) {
                                follower.hold(pedro(x, y));       // turn in place to heading 0 (checked clear)
                                state = State.TURNING;
                                legT.reset();
                                log.row(clock.seconds(), i, s.label, s.x, s.y, x, y, h, errIn, "TURN TO 0");
                                break;
                            }
                            target = m.target;
                            targetIdx = recovering ? i - 1 : i;
                            // hold heading 0 the short way (the pose heading may read 359 deg, not -1)
                            double h0 = p.heading(), d = Math.IEEEremainder(0 - h0, 2 * Math.PI);
                            Pose to = pedro(target.x, target.y);
                            legFraction = LR1PedroConstants.legSpeed(SPEED, p, to);   // boost only if SIDEWAYS_BOOST
                            follower.follow(line(p, to).linear(h0, h0 + d)
                                    .with(LR1PedroConstants.foresightConfig.maxPathSpeed.at(legFraction)));
                            started = true;
                            legT.reset();
                            watch.start(0, Math.hypot(x - target.x, y - target.y));
                            legX = x;
                            legY = y;
                            break;
                        }
                        double legS = legT.seconds(), legIn = Math.hypot(x - legX, y - legY);
                        double toTarget = Math.hypot(x - target.x, y - target.y);
                        LegWatch.Verdict v = watch.update(legS, toTarget);
                        boolean arrived = legS > 0.3 && !follower.isBusy();
                        if (arrived || v == LegWatch.Verdict.SHORT) {
                            started = false;
                            double tol = LegWatch.arriveTolIn(TourPlan.plannedLegIn(plan, targetIdx), ARRIVE_MIN_IN, NEAR_END_IN);
                            LegWatch.Arrival a = LegWatch.judge(toTarget, tol, legRetries, LEG_RETRIES);
                            if (a == LegWatch.Arrival.ACCEPT) {
                                // 9 Dec review: reached = close enough AND the next move is clear from where it REALLY
                                // is (e.g. the full 2 in off our wall before sliding sideways); else drive it again
                                int nextIdx = recovering ? i : i + 1;
                                if (nextIdx < plan.size() && !TourPlan.readyFor(plan, nextIdx, x, y, p.heading())) {
                                    a = LegWatch.judge(Double.POSITIVE_INFINITY, tol, legRetries, LEG_RETRIES);
                                }
                            }
                            if (a == LegWatch.Arrival.GIVE_UP && !recovering && i == plan.size() - 1) {
                                a = LegWatch.Arrival.ACCEPT;     // HOME: finish and show the gap (that IS the drift check)
                            }
                            if (a != LegWatch.Arrival.ACCEPT) {
                                stop(follower, hw);
                                log.row(clock.seconds(), i, target.label, target.x, target.y, x, y, h, toTarget,
                                        a == LegWatch.Arrival.RETRY ? "NOT THERE - AGAIN" : "NOT THERE - STUCK",
                                        legS, legIn, legIn / legS, legFraction);
                                if (a == LegWatch.Arrival.RETRY) {
                                    legRetries++;
                                    if (recovering) {
                                        recoveries--;                // the same recovery leg again, not a new one
                                    }
                                    state = State.DRIVING;           // nextMove from here: the same stop again
                                } else {
                                    state = State.STUCK;
                                    stuckWhy = String.format("%s: %.1f in away (or the next move is not clear) after %d tries",
                                            target.label, toTarget, LEG_RETRIES + 1);
                                }
                                break;
                            }
                            if (!arrived) {
                                // Pedro was still braking: hold the stop only if that short (turning) move is clear
                                if (TourPlan.moveProblem(x, y, p.heading(), target.x, target.y,
                                        TourPlan.wallsChecked(targetIdx, plan.size())) == null) {
                                    follower.hold(pedro(target.x, target.y));
                                } else {
                                    stop(follower, hw);
                                }
                            }
                            log.row(clock.seconds(), i, target.label, target.x, target.y, x, y, h, toTarget,
                                    (arrived ? "ARRIVED" : "SHORT") + (recovering ? " (back onto the route)" : ""),
                                    legS, legIn, legIn / legS, legFraction);
                            if (recovering) {
                                state = State.DRIVING;           // now try stop i again, from here
                            } else {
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
                                    recoveries = 0;                  // a new route stop: a fresh retry budget
                                    legRetries = 0;
                                }
                            }
                        } else if (v == LegWatch.Verdict.STUCK) {
                            state = State.STUCK;
                            stuckWhy = "";
                            stop(follower, hw);
                            log.row(clock.seconds(), i, target.label, target.x, target.y, x, y, h, toTarget, "STUCK",
                                    legS, legIn, legIn / legS, legFraction);
                        }
                        break;
                    case TURNING:
                        if (Math.abs(TourPlan.turnToZero(p.heading())) <= TourPlan.TURN_DONE_RAD) {
                            state = State.DRIVING;               // facing the HIVE again: check the move again
                        } else if (legT.seconds() > TURN_S) {
                            state = State.STUCK;
                            stop(follower, hw);
                            log.row(clock.seconds(), i, s.label, s.x, s.y, x, y, h, errIn, "TURN STUCK");
                        }
                        break;
                    case PAUSE:
                        if (legT.seconds() > PAUSE_S) {
                            state = State.DRIVING;
                        }
                        break;
                    case STUCK:
                    case STOPPED:
                    case BLOCKED:
                        if (aPress) {                            // go on from where it is now (checked again)
                            state = State.DRIVING;
                            started = false;
                            recoveries = 0;
                            legRetries = 0;
                            stuckWhy = "";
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
                    telemetry.addLine(stuckWhy.isEmpty()
                            ? "!! STUCK (not 1 in closer in " + STUCK_S + " s). Clear it, then A = go on"
                            : "!! NOT AT THE STOP: " + stuckWhy + ". Clear it, then A = go on");
                } else if (state == State.BLOCKED) {
                    telemetry.addLine("!! NOT CLEAR from here " + blockedWhy);
                    telemetry.addLine("Push the robot onto the planned stop by hand, then A = go on");
                } else if (state == State.STOPPED) {
                    telemetry.addLine("STOPPED (B). A = go on");
                } else if (state == State.DONE) {
                    telemetry.addLine("HOME. The back should be " + TourPlan.HOME_GAP_IN + " in off the wall,");
                    telemetry.addLine("centred on the start mark, square to the wall.");
                    telemetry.addData("Pedro thinks", "back %.1f in off the wall, %.1f in sideways, %.1f deg",
                            x - TourPlan.REAR_IN + TourPlan.WALL, y - TourPlan.startY(), h);
                    telemetry.addLine("Measure the real gap + offset: the difference = Pedro's drift");
                }
                telemetry.update();
                double now = clock.seconds(), dt = now - traceT;
                Map<String, Object> drive = follower.drivetrain.debug();
                Foresight fs = follower.algorithm() instanceof Foresight ? (Foresight) follower.algorithm() : null;
                if (dt > 0) {
                    trace.row(now, i, state, follower.isBusy(), x, y, h, (x - traceX) / dt, (y - traceY) / dt,
                            hw.fl == null ? 0 : hw.fl.getPower(), hw.bl == null ? 0 : hw.bl.getPower(),
                            hw.fr == null ? 0 : hw.fr.getPower(), hw.br == null ? 0 : hw.br.getPower(),
                            loopN++ % 20 == 0 ? hw.volts() : Double.NaN, num(drive, "forward"),
                            num(drive, "strafe"), num(drive, "turn"), fs == null ? Double.NaN : fs.targetVelocity(),
                            fs != null && fs.isBraking(), follower.following() ? follower.remainingDistance() : 0);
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

    private static double num(Map<String, Object> m, String key) {
        Object o = m.get(key);
        return o instanceof Number ? ((Number) o).doubleValue() : Double.NaN;
    }

    private static Pose pedro(double x, double y) {
        return new Pose(x + 72, y + 72, 0);
    }
}
