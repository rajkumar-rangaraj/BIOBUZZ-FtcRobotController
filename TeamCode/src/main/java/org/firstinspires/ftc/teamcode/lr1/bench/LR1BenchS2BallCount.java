package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.logic.CurrentStepDetector;
import org.firstinspires.ftc.teamcode.lr1.logic.EventMatcher;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.MotorGuard;
import org.firstinspires.ftc.teamcode.lr1.logic.NoiseMeter;
import org.firstinspires.ftc.teamcode.lr1.logic.TunableParams;

/*
 * TEST_PLAN G407-S2 / G407-S4: count balls IN from the indexer motor current (no ball sensor).
 * Bench: indexer 1150 motor + Gecko 48s on the LRB1 two-shaft jig (docs/BENCH_TESTS.md test 1). Needs only "indexer".
 *
 *   Y            indexer RUN / STOP (power = "power", LOAD 0.19 = 0.18 m/s ball speed)
 *   B (hold)     indexer backwards 0.3 (clear a ball)
 *   A            GROUND TRUTH: ONE ball touched the shaft-0 tyres now
 *   X            GROUND TRUTH: TWO touching balls went in now
 *   RB           mark the battery as LOW (S4 sag run, logged)
 *   BACK         reset all counts (new run)
 *   D-pad        detector thresholds (live)
 *
 * Every loop (as fast as the hub answers) is logged: /sdcard/lr1/s2count_*.csv. docs/bench/bench_analyze.py
 * replays any threshold on that file afterwards.
 */
@Disabled // 11 Dec OpMode cleanup: old ball-count bench, done
@TeleOp(name = "LR1 S2 Ball Count (indexer current)", group = "LR1 Bench")
public class LR1BenchS2BallCount extends LR1BenchBase {

    @Override
    protected void runBench() {
        if (!setUp("LR1 S2 Ball Count", LR1Config.INDEXER)) {
            return;
        }
        DcMotorEx ix = hw.indexer;
        TunableParams p = new TunableParams()
                .add("power", LR1Config.INDEX_LOAD_POWER, 0.01, 0.0, 1.0, "%.2f")
                .add("thrA", 0.25, 0.01, 0.02, 2.0, "%.2f")
                .add("windowS", 0.06, 0.01, 0.02, 0.30, "%.2f")
                .add("velDipPct", 3, 1, 0, 40, "%.0f")
                .add("lockoutS", 0.15, 0.01, 0.0, 1.0, "%.2f")
                .addSwitch("useEncoder", true)
                .addSwitch("loop20ms", true);
        CurrentStepDetector det = new CurrentStepDetector();
        EventMatcher match = new EventMatcher();
        NoiseMeter noise = new NoiseMeter();
        MotorGuard guard = new MotorGuard();
        CsvLog log = new CsvLog("s2count", "t", "cmd", "out", "amps", "vel", "pos", "volts", "step", "dip", "edge",
                "truth", "guard", "lowBattery", "params");
        showIntro("LR1 S2 Ball Count (G407-S2 / S4)",
                "Y run/stop  A = 1 ball in  X = 2 balls in  B hold = back  BACK = reset",
                "Feed 50 singles (>= 1.5 s apart) and 20 touching pairs.");

        boolean running = false, lowBattery = false;
        double runStart = 0, lastEdge = -10, volts = hw.volts(), lastT = 0;
        int loopN = 0, paramVersion = -1;
        String lastSummary = "";

        while (opModeIsActive()) {
            hw.refresh();
            double t = clock.seconds();
            double vel = ix.getVelocity();
            int pos = ix.getCurrentPosition();
            double amps = LR1Hardware.amps(ix);
            if (loopN++ % 25 == 0) {
                volts = hw.volts();
            }
            if (p.version() != paramVersion) {
                paramVersion = p.version();
                det.thresholdA = p.get("thrA");
                det.windowS = p.get("windowS");
                det.velDipFrac = p.get("velDipPct") / 100.0;
                det.lockoutS = p.get("lockoutS");
                det.requireVelDip = p.on("useEncoder");
                det.samplePeriodS = p.on("loop20ms") ? 0.02 : 0.0;
            }

            if (gamepad1.yWasPressed()) {
                running = !running;
                runStart = t;
                det.reset();
                guard.reset();
            }
            if (gamepad1.rightBumperWasPressed()) {
                lowBattery = !lowBattery;
            }
            if (gamepad1.backWasPressed()) {
                match.reset();
                det.reset();
                noise.reset();
                guard.reset();
                lastSummary = "";
            }
            int truth = 0;
            if (gamepad1.aWasPressed()) {
                truth = 1;
            } else if (gamepad1.xWasPressed()) {
                truth = 2;
            }
            if (truth > 0) {
                match.addTruth(t, truth);
            }
            boolean changed = tune(p);

            double cmd = gamepad1.b ? -0.3 : (running ? p.get("power") : 0.0);
            double out = guard.update(t, cmd, amps, vel);
            ix.setPower(out);

            boolean settled = running && !gamepad1.b && t - runStart > 0.5;
            boolean edge = false;
            if (settled) {
                edge = det.update(t, amps, vel);
            }
            if (edge) {
                match.addEdge(t);
                lastEdge = t;
                gamepad1.rumble(80);
            }
            boolean quiet = settled && match.sinceLastTruth(t) > 1.0 && t - lastEdge > 1.0 && t - runStart > 1.5;
            noise.update(t, amps, quiet);

            log.row(t, cmd, out, amps, vel, pos, volts, det.step(), det.dip(), edge ? 1 : 0, truth,
                    guard.state().toString(), lowBattery ? 1 : 0, (loopN == 1 || changed) ? p.compact() : "");

            if (screenDue()) {
                EventMatcher.Result r = match.evaluate();
                lastSummary = r.summary();
                telemetry.addData("Indexer", "%s  cmd %.2f  out %.2f  %s", running ? "RUN" : "stop", cmd, out, guard.state());
                telemetry.addData("Live", "%.2f A  %.0f t/s  step %.2f A  dip %.0f %%", amps, vel, det.step(),
                        100 * det.dip());
                telemetry.addData("Edges / presses", "%d edges, %d presses (%d balls)", det.edges(), match.presses(),
                        match.truthBalls());
                telemetry.addLine(lastSummary);
                telemetry.addData("Step size", "mean %.2f A sd %.2f (n %d)   noise %.3f A (n %d)",
                        det.edgeSteps().mean(), det.edgeSteps().sd(), det.edgeSteps().count(), noise.sd(), noise.samples());
                telemetry.addData("Battery", "%.2f V %s   loop %.0f Hz", volts, lowBattery ? "(LOW run)" : "", loopHz());
                verdict(r, det, noise, lowBattery);
                showParams(p);
                telemetry.addData("Log", log.status());
                telemetry.update();
            }
            lastT = t;
        }
        ix.setPower(0);
        EventMatcher.Result r = match.evaluate();
        CsvLog sum = new CsvLog("s2summary", "item", "value");
        sum.row("params", p.compact());
        sum.row("summary", r.summary());
        sum.row("singles", r.singles);
        sum.row("single_hit", r.singleHit);
        sum.row("single_miss", r.singleMiss);
        sum.row("single_double", r.singleDouble);
        sum.row("pairs", r.pairs);
        sum.row("pair_two_edges", r.pairResolved);
        sum.row("pair_merged", r.pairMerged);
        sum.row("false_edges", r.falseEdges);
        sum.row("step_mean_A", det.edgeSteps().mean());
        sum.row("step_sd_A", det.edgeSteps().sd());
        sum.row("noise_sd_A", noise.sd());
        sum.row("low_battery_run", lowBattery ? 1 : 0);
        sum.row("run_seconds", lastT);
        sum.close();
        log.close();
    }

    private void verdict(EventMatcher.Result r, CurrentStepDetector det, NoiseMeter noise, boolean low) {
        if (r.singles < 50) {
            telemetry.addLine(String.format("S2 singles: %d / 50 fed so far", r.singles));
        } else {
            boolean s2 = r.singleHit >= Math.ceil(0.98 * r.singles);
            boolean s4 = r.singleHit >= Math.ceil(0.94 * r.singles);
            telemetry.addLine((low ? "S4 (11.6 V) edges seen >= 47/50: " + passFail(s4)
                    : "S2 every single seen once (>= 49/50): " + passFail(s2))
                    + String.format("  (%d / %d)", r.singleHit, r.singles));
        }
        if (r.pairs > 0) {
            telemetry.addLine(String.format("Pairs: two edges %d / %d (S2 wants all) | merged %d (S4: <= 14 / 20)",
                    r.pairResolved, r.pairs, r.pairMerged));
        }
        if (det.edgeSteps().count() >= 10) {
            telemetry.addLine("S4 step >= 0.40 A: " + passFail(det.edgeSteps().mean() >= 0.40)
                    + "   noise <= 0.10 A: " + passFail(noise.sd() <= 0.10));
        }
    }
}
