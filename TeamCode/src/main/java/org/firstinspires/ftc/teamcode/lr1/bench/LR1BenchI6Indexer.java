package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.MotorGuard;
import org.firstinspires.ftc.teamcode.lr1.logic.RunningStats;
import org.firstinspires.ftc.teamcode.lr1.logic.TunableParams;

/*
 * TEST_PLAN I6 (indexer tyres + the 3 : 4 speed step) on the LRB1 two-shaft jig: shaft 0 (2 x Gecko 48, GT2 40T,
 * 575 RPM) and shaft 1 (1 x Gecko 48, GT2 30T, 767 RPM), motor 16T -> 24T HTD to shaft 1. Needs only "indexer".
 *
 *   Y        RUN-IN: "runPower" for "runS" seconds with NO balls (default 1.0 for 120 s); PASS = mean current <= 0.6 A
 *   A        BALL MODE on / off at "ballPower" (1.0 = I6 full speed; 0.19 = LOAD)
 *   X        a ball went through cleanly             B   a ball HESITATED / stalled at the speed step
 *   BACK     reset counts                            D-pad  parameters
 * The software current protection (MotorGuard) is always on: a stall stops the motor (counted as a stall).
 */
@Disabled // 11 Dec OpMode cleanup: indexer run-in bench, done
@TeleOp(name = "LR1 I6 Indexer Run-in + Speed Step", group = "LR1 Bench")
public class LR1BenchI6Indexer extends LR1BenchBase {

    private enum Mode { IDLE, RUN_IN, BALLS }

    @Override
    protected void runBench() {
        if (!setUp("LR1 I6 Indexer", LR1Config.INDEXER)) {
            return;
        }
        DcMotorEx ix = hw.indexer;
        TunableParams p = new TunableParams()
                .add("runPower", 1.0, 0.05, 0.0, 1.0, "%.2f")
                .add("runS", 120, 10, 10, 600, "%.0f")
                .add("ballPower", 1.0, 0.05, 0.0, 1.0, "%.2f")
                .add("maxMeanA", 0.6, 0.05, 0.1, 3.0, "%.2f");
        MotorGuard guard = new MotorGuard();
        RunningStats runAmps = new RunningStats();
        RunningStats ballAmps = new RunningStats();
        CsvLog log = new CsvLog("i6indexer", "t", "mode", "cmd", "out", "amps", "vel", "motorRpm", "shaft1Rpm",
                "shaft0Rpm", "volts", "event", "guard");
        showIntro("LR1 I6 Indexer run-in + 3:4 speed step",
                "Y = 2-min run-in (no balls)   A = ball mode   X = ball ok   B = ball hesitated",
                "Hands clear: the jig runs at full speed.");

        Mode mode = Mode.IDLE;
        double modeStart = 0, volts = hw.volts(), peakRun = 0;
        int loopN = 0, ballsOk = 0, ballsHesitated = 0, guardTripsAtBallStart = 0;
        boolean runInDone = false;
        double runInMean = Double.NaN;

        while (opModeIsActive()) {
            hw.refresh();
            double t = clock.seconds();
            double vel = ix.getVelocity();
            double amps = LR1Hardware.amps(ix);
            if (loopN++ % 25 == 0) {
                volts = hw.volts();
            }
            double motorRpm = vel * 60.0 / LR1Config.TICKS_1150;
            double s1 = motorRpm * LR1Config.INDEX_MOTOR_TO_SHAFT1, s0 = s1 * LR1Config.INDEX_SHAFT1_TO_SHAFT0;
            String event = "";

            if (gamepad1.yWasPressed()) {
                if (mode == Mode.RUN_IN) {
                    mode = Mode.IDLE;
                    event = "run-in aborted";
                } else {
                    mode = Mode.RUN_IN;
                    modeStart = t;
                    runAmps.reset();
                    peakRun = 0;
                    runInDone = false;
                    guard.reset();
                    event = "run-in start";
                }
            }
            if (gamepad1.aWasPressed()) {
                mode = mode == Mode.BALLS ? Mode.IDLE : Mode.BALLS;
                modeStart = t;
                guard.reset();
                guardTripsAtBallStart = guard.totalTrips();
                event = mode == Mode.BALLS ? "ball mode start" : "ball mode stop";
            }
            if (mode == Mode.BALLS && gamepad1.xWasPressed()) {
                ballsOk++;
                event = "ball ok";
            }
            if (mode == Mode.BALLS && gamepad1.bWasPressed()) {
                ballsHesitated++;
                event = "ball HESITATED";
            }
            if (gamepad1.backWasPressed()) {
                ballsOk = 0;
                ballsHesitated = 0;
                ballAmps.reset();
                guard.reset();
                guardTripsAtBallStart = guard.totalTrips();
            }
            tune(p);

            double cmd = 0;
            if (mode == Mode.RUN_IN) {
                cmd = p.get("runPower");
                double el = t - modeStart;
                if (el > 10) {                      // after spin-up and the first warm-up
                    runAmps.add(amps);
                    peakRun = Math.max(peakRun, amps);
                }
                if (el >= p.get("runS")) {
                    mode = Mode.IDLE;
                    runInDone = true;
                    runInMean = runAmps.mean();
                    event = String.format("run-in done mean %.2f A", runInMean);
                    gamepad1.rumble(500);
                }
            } else if (mode == Mode.BALLS) {
                cmd = p.get("ballPower");
                ballAmps.add(amps);
            }
            double out = guard.update(t, cmd, amps, vel);
            ix.setPower(out);
            log.row(t, mode.toString(), cmd, out, amps, vel, motorRpm, s1, s0, volts, event, guard.state().toString());

            if (screenDue()) {
                telemetry.addData("Mode", "%s  %s", mode, mode == Mode.RUN_IN
                        ? String.format("%.0f / %.0f s", t - modeStart, p.get("runS")) : "");
                telemetry.addData("Motor", "%.2f A  %.0f RPM  -> shaft 1 %.0f RPM, shaft 0 %.0f RPM (3:4 step)", amps,
                        motorRpm, s1, s0);
                telemetry.addData("Guard", "%s  trips %d %s", guard.state(), guard.totalTrips(), guard.lastReason());
                telemetry.addData("Run-in current", "mean %.2f A  sd %.2f  peak %.2f A (after 10 s)", runAmps.mean(),
                        runAmps.sd(), peakRun);
                if (runInDone) {
                    telemetry.addLine(String.format("I6 run-in mean %.2f A <= %.2f A: %s", runInMean, p.get("maxMeanA"),
                            passFail(runInMean <= p.get("maxMeanA"))));
                    telemetry.addLine("Now: feel the shafts/bearings (warm OK, hot = FAIL), look for rub marks.");
                }
                int stalls = guard.totalTrips() - guardTripsAtBallStart;
                telemetry.addData("Balls", "ok %d, HESITATED %d, motor stalls %d  (ball-mode mean %.2f A)", ballsOk,
                        ballsHesitated, stalls, ballAmps.mean());
                if (ballsOk + ballsHesitated >= 50) {
                    telemetry.addLine("I6 50 balls with no stall: " + passFail(stalls == 0 && ballsHesitated == 0));
                }
                telemetry.addData("Battery", "%.2f V   loop %.0f Hz", volts, loopHz());
                showParams(p);
                telemetry.addData("Log", log.status());
                telemetry.update();
            }
        }
        ix.setPower(0);
        log.close();
    }
}
