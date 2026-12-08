package org.firstinspires.ftc.teamcode.lr1.pedro;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import org.firstinspires.ftc.teamcode.lr1.localization.PoseSession;

/*
 * 1-minute check that Pedro STRAFES properly (6 Dec Field Tour: sideways at 0.30 crawled at 2.7 in/s, then stuck).
 * From where the robot stands, Pedro drives at 0.30 of top speed: LEFT 24 in, back RIGHT, FORWARD 24 in, BACK.
 * Each leg: time, distance, average + peak speed, end error, verdict (LegStats) on the screen and in strafetest_*.csv
 * (per-loop trace: strafetrace_*.csv). Needs 3 ft clear on the LEFT and in FRONT. B = stop. A Pinpoint fault, B or an
 * 8 s leg time-out zeroes the drive at once and skips the remaining legs.
 * INIT default = what the tour + AUTOs use (LR1PedroConstants: hub SPEED CONTROL, no boost) - should PASS.
 * X = RAW power instead (reproduces the 6 Dec SLOW / STALLED sideways), Y = sideways boost on (LegSpeed).
 */
@TeleOp(name = "LR1 Pedro Strafe Test", group = "LR1 Pedro Tuning")
public class LR1PedroStrafeTest extends LinearOpMode {
    public static final double DISTANCE_IN = 24;
    public static final double SPEED = 0.30;
    public static final double LEG_TIMEOUT_S = 8.0;
    public static final double PAUSE_S = 0.5;

    @Override
    public void runOpMode() {
        GoBildaPinpointDriver pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, LR1Config.PINPOINT);
        PinpointLocalizer localizer = LR1PedroConstants.localizer(hardwareMap);
        // Pedro may write power only on a READY Pinpoint + finite pose - judged on the very read it drives on
        // final gate inside follower.update(): STOP, B, the leg deadline and Pedro's own fresh Pinpoint read
        gate = new GatedDrivetrain(LR1PedroConstants.drivetrain(hardwareMap),
                () -> refusal(pinpoint, localizer.pose()));
        Follower follower = new Follower(localizer, gate, new Foresight(LR1PedroConstants.foresightConfig));
        VoltageSensor battery = null;
        for (VoltageSensor v : hardwareMap.voltageSensor) {
            battery = v;
            break;
        }
        boolean raw = false, boost = false;
        while (opModeInInit()) {
            if (gamepad1.xWasPressed()) {
                raw = !raw;
            }
            if (gamepad1.yWasPressed()) {
                boost = !boost;
            }
            telemetry.addLine("LR1 Pedro Strafe Test: LEFT 24 in + back, FORWARD 24 in + back at " + SPEED);
            telemetry.addLine("Needs 3 ft clear on the LEFT and in FRONT. B = stop");
            telemetry.addData("X  motor mode", raw ? "RAW POWER (reproduces the 6 Dec problem)"
                    : "hub speed control (as the tour + AUTOs)");
            telemetry.addData("Y  sideways boost", boost
                    ? "ON (min sideways power " + LR1PedroConstants.MIN_SIDEWAYS_POWER + ")"
                    : "OFF (plain " + SPEED + ", as the tour + AUTOs)");
            if (!LR1PedroConstants.FORESIGHT_TUNED) {
                telemetry.addLine("!! Foresight NOT tuned: will not drive");
            }
            telemetry.addData("Battery", "%.2f V", battery == null ? Double.NaN : battery.getVoltage());
            telemetry.addData("Pinpoint", pinpoint == null ? "MISSING - will not drive" : pinpoint.getDeviceStatus());
            telemetry.update();
            sleep(20);
        }
        if (!opModeIsActive() || !LR1PedroConstants.FORESIGHT_TUNED) {
            follower.stop();
            follower.drivetrain.stop();
            return;
        }
        LR1PedroConstants.setDriveRunMode(hardwareMap,
                raw ? DcMotor.RunMode.RUN_WITHOUT_ENCODER : LR1PedroConstants.DRIVE_RUN_MODE);
        follower.setPose(Pose.zero());
        PoseSession.invalidate("LR1 Pedro Strafe Test reset the Pinpoint pose");
        follower.update();

        String[] names = {"LEFT 24 (sideways)", "RIGHT back (sideways)", "FORWARD 24", "BACK"};
        Pose[] targets = {new Pose(0, DISTANCE_IN, 0), Pose.zero(), new Pose(DISTANCE_IN, 0, 0), Pose.zero()};
        boolean[] sideways = {true, true, false, false};
        List<LegStats> legs = new ArrayList<>();
        List<Boolean> legSideways = new ArrayList<>();
        CsvLog log = new CsvLog("strafetest", "leg", "name", "mode", "boost", "speedFraction", "targetInS", "seconds",
                "distanceIn", "avgInS", "peakInS", "endErrIn", "headingDeg", "verdict", "volts");
        CsvLog trace = new CsvLog("strafetrace", "t", "leg", "x", "y", "headingDeg", "speedInS", "pedroFwd",
                "pedroStrafe", "pedroTurn", "busy");
        clock.reset();
        String mode = raw ? "raw" : "speedControl";
        String abort = null;                 // why the remaining legs were skipped (localization, time-out, B)
        try {
            for (int leg = 0; leg < targets.length && opModeIsActive(); leg++) {
                abort = step(follower, pinpoint);
                if (abort != null) {
                    break;
                }
                Pose from = follower.pose(), to = targets[leg];
                double frac = LR1PedroConstants.legSpeed(SPEED, from, to, boost);
                LegStats st = new LegStats(names[leg], LR1PedroConstants.targetSpeed(frac, from, to));
                follower.follow(line(from, to).constant(0)
                        .with(LR1PedroConstants.foresightConfig.maxPathSpeed.at(frac)));
                double t0 = clock.seconds();
                legName = names[leg];
                legDeadline = t0 + LEG_TIMEOUT_S;
                st.start(t0, from.x(), from.y());
                boolean pedroDone = false;
                while (opModeIsActive()) {
                    abort = step(follower, pinpoint);
                    if (abort != null) {
                        break;                                // drive already zeroed - no hold, no catch-up
                    }
                    Pose p = follower.pose();
                    double t = clock.seconds();
                    double speed = follower.velocity().linSpeed();
                    st.sample(t, p.x(), p.y(), speed);
                    Map<String, Object> d = follower.drivetrain.debug();
                    trace.row(t, leg, p.x(), p.y(), Math.toDegrees(p.heading()), speed, d.get("forward"),
                            d.get("strafe"), d.get("turn"), follower.isBusy());
                    if (t - t0 > 0.3 && !follower.isBusy()) {
                        pedroDone = true;
                        break;
                    }
                    show(legs, st, mode, boost, null);
                }
                legDeadline = Double.POSITIVE_INFINITY;
                Pose p = follower.pose();
                st.finish(clock.seconds(), p.x(), p.y(), pedroDone);   // a refused tick = not done (no OK)
                legs.add(st);
                legSideways.add(sideways[leg]);
                log.row(leg, names[leg], mode, boost, frac, st.targetSpeed, st.seconds(), st.distance(),
                        st.avgSpeed(), st.peakSpeed(), p.distance(to), Math.toDegrees(p.heading()),
                        abort == null ? st.verdict() : st.verdict() + " - " + abort,
                        battery == null ? Double.NaN : battery.getVoltage());
                if (abort != null || !pedroDone) {
                    halt(follower);
                    break;
                }
                double pause = clock.seconds();
                while (opModeIsActive() && clock.seconds() - pause < PAUSE_S) {
                    abort = step(follower, pinpoint);          // Pedro holds the leg's end (its own path end)
                    if (abort != null) {
                        break;
                    }
                    show(legs, null, mode, boost, null);
                }
                if (abort != null) {
                    break;
                }
            }
            halt(follower);
            String result = abort != null ? "STOPPED: " + abort + " - remaining legs skipped"
                    : LegStats.overall(legs, legSideways);
            while (opModeIsActive()) {
                show(legs, null, mode, boost, result);
            }
        } finally {
            follower.stop();
            follower.drivetrain.stop();
            log.close();
            trace.close();
        }
    }

    private final ElapsedTime clock = new ElapsedTime();
    private GatedDrivetrain gate;
    private double legDeadline = Double.POSITIVE_INFINITY;
    private String legName = "";

    /** null = Pedro may write power now; otherwise why not (STOP, B, the leg deadline, the localization) */
    private String refusal(GoBildaPinpointDriver pinpoint, Pose p) {
        if (isStopRequested()) {
            return "STOP pressed";
        }
        if (gamepad1.b) {
            return "B pressed";
        }
        if (clock.seconds() > legDeadline) {
            return legName + " timed out (" + LEG_TIMEOUT_S + " s)";
        }
        return localizationProblem(pinpoint, p);
    }

    /**
     * One control step. null = Pedro drove; otherwise the drive is already zeroed and this says why. Checked before
     * Pedro runs, again inside f.update() by the GatedDrivetrain right before it would write power (on Pedro's own
     * fresh Pinpoint read - a refusal zeroes the motors and is reported here), and once more after.
     */
    private String step(Follower f, GoBildaPinpointDriver pinpoint) {
        String why = refusal(pinpoint, f.pose());
        if (why == null) {
            f.update();
            why = gate.refused() != null ? gate.refused() : refusal(pinpoint, f.pose());
        }
        if (why != null) {
            halt(f);
        }
        return why;
    }

    /** null = the Pinpoint is READY and the pose is finite; otherwise why the robot must not drive */
    private static String localizationProblem(GoBildaPinpointDriver pinpoint, Pose p) {
        if (pinpoint == null) {
            return "no Pinpoint '" + LR1Config.PINPOINT + "'";
        }
        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            return "Pinpoint " + pinpoint.getDeviceStatus();
        }
        if (p == null || !Double.isFinite(p.x()) || !Double.isFinite(p.y()) || !Double.isFinite(p.heading())) {
            return "pose not a number";
        }
        return null;
    }

    private static void halt(Follower f) {
        f.stop();
        f.drivetrain.stop();
    }

    private void show(List<LegStats> legs, LegStats running, String mode, boolean boost, String result) {
        if (result != null) {
            telemetry.addLine(result);
        }
        telemetry.addData("Mode", "%s, sideways boost %s", mode, boost ? "ON" : "OFF");
        for (LegStats s : legs) {
            telemetry.addLine(s.toString());
        }
        if (running != null) {
            telemetry.addLine("driving: " + running.name + String.format("  %.1f s  %.1f in", running.seconds(),
                    running.distance()));
        }
        telemetry.addLine("PASS = each leg OK: done < " + LEG_TIMEOUT_S + " s, peak >= "
                + (int) (LegStats.SLOW_FRACTION * 100) + "% of target");
        telemetry.update();
    }
}
