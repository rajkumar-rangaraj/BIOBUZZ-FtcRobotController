package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.RunningStats;
import org.firstinspires.ftc.teamcode.lr1.logic.TunableParams;

import java.util.Locale;

/*
 * TEST_PLAN BL1 (b) on the bench: 200 RETRACT / BLOCK cycles of the blocker servo with the v12.1 timing
 * (RETRACT, wait 0.71 s, BLOCK, wait). No servo feedback exists: every "checkEvery" cycles the OpMode stops and asks
 * whether the pin reached BOTH ends every time (watch / film at 240 fps; the screen shows the cycle number big).
 * Needs "blocker". The last command before the OpMode ends is ALWAYS BLOCK (SOFTWARE_PLAN: BLOCK first on stop).
 *
 *   Y      start / pause cycling          X  LOADED flag on / off (logged: cycles 101-200 with the stack pressing)
 *   LB     (paused) go to BLOCK           RB (paused) go to RETRACT and HOLD there (BL1 c / d: then pull the battery
 *                                            or press STOP and see where the springs leave the pin)
 *   D-pad  blockPos / retractPos / dwells / cycles
 */
@Disabled // 11 Dec OpMode cleanup: old blocker crank bench, done (v12.1 drop gate now)
@TeleOp(name = "LR1 BL1 Blocker 200 Cycles", group = "LR1 Bench")
public class LR1BenchBL1 extends LR1BenchBase {

    @Override
    protected void runBench() {
        if (!setUp("LR1 BL1 Blocker cycles", LR1Config.BLOCKER)) {
            return;
        }
        TunableParams p = new TunableParams()
                .add("blockPos", LR1Config.BLOCKER_BLOCK_POS, 0.005, 0.0, 1.0, "%.3f")
                .add("retractPos", LR1Config.BLOCKER_RETRACT_POS, 0.005, 0.0, 1.0, "%.3f")
                .add("retractDwellS", LR1Config.BLOCKER_DWELL_S, 0.01, 0.2, 3.0, "%.2f")
                .add("blockDwellS", 0.60, 0.01, 0.2, 3.0, "%.2f")
                .add("cycles", 200, 10, 10, 1000, "%.0f")
                .add("checkEvery", 20, 5, 5, 200, "%.0f");
        CsvLog log = new CsvLog("bl1cycles", "t", "cycle", "command", "pos", "dwellPrevS", "loaded", "check");
        showIntro("LR1 BL1 blocker cycles (v12.1 timing)",
                "Y start/pause  X loaded flag  LB block  RB retract+hold",
                "Film 10 cycles at 240 fps: retract must take <= 0.71 s.");

        boolean running = false, loaded = false, retracted = false;
        int cycle = 0, checksOk = 0, checksBad = 0;
        double phaseAt = 0;
        RunningStats retractDwell = new RunningStats();
        hw.blocker.setPosition(p.get("blockPos"));

        while (opModeIsActive()) {
            double t = clock.seconds();
            tune(p);
            if (gamepad1.yWasPressed()) {
                running = !running;
                if (running) {
                    retracted = false;
                    phaseAt = t - p.get("blockDwellS");    // start with a RETRACT now
                } else {
                    hw.blocker.setPosition(p.get("blockPos"));
                    retracted = false;
                    log.row(t, cycle, "BLOCK (pause)", p.get("blockPos"), "", loaded ? 1 : 0, "");
                }
            }
            if (gamepad1.xWasPressed()) {
                loaded = !loaded;
            }
            if (!running && gamepad1.leftBumperWasPressed()) {
                hw.blocker.setPosition(p.get("blockPos"));
                log.row(t, cycle, "BLOCK (manual)", p.get("blockPos"), "", loaded ? 1 : 0, "");
            }
            if (!running && gamepad1.rightBumperWasPressed()) {
                hw.blocker.setPosition(p.get("retractPos"));
                log.row(t, cycle, "RETRACT HOLD (manual)", p.get("retractPos"), "", loaded ? 1 : 0, "");
            }

            if (running) {
                double since = t - phaseAt;
                if (!retracted && since >= p.get("blockDwellS")) {
                    hw.blocker.setPosition(p.get("retractPos"));
                    log.row(t, cycle + 1, "RETRACT", p.get("retractPos"), since, loaded ? 1 : 0, "");
                    retracted = true;
                    phaseAt = t;
                } else if (retracted && since >= p.get("retractDwellS")) {
                    hw.blocker.setPosition(p.get("blockPos"));
                    retractDwell.add(since);
                    cycle++;
                    log.row(t, cycle, "BLOCK", p.get("blockPos"), since, loaded ? 1 : 0, "");
                    retracted = false;
                    phaseAt = t;
                    if (cycle % (int) p.get("checkEvery") == 0 || cycle >= p.get("cycles")) {
                        sleep((long) (1000 * p.get("blockDwellS")));
                        boolean ok = ask(String.format(Locale.US, "CYCLE %d: did the pin reach BOTH ends EVERY time "
                                + "since the last check (no stall, no buzz, springs on)?", cycle));
                        if (ok) {
                            checksOk++;
                        } else {
                            checksBad++;
                        }
                        log.row(clock.seconds(), cycle, "CHECK", "", "", loaded ? 1 : 0, ok ? "ok" : "FAIL");
                        phaseAt = clock.seconds();
                        if (cycle >= p.get("cycles")) {
                            running = false;
                        }
                    }
                }
            }

            if (screenDue()) {
                telemetry.addLine(String.format(Locale.US, "CYCLE  %d / %.0f   %s%s", cycle, p.get("cycles"),
                        running ? (retracted ? "RETRACT" : "BLOCK") : "PAUSED", loaded ? "   LOADED" : ""));
                telemetry.addData("Retract dwell", "mean %.3f s  min %.3f s (command timing; video gives the travel)",
                        retractDwell.mean(), retractDwell.min());
                telemetry.addData("Checks", "ok %d  FAIL %d", checksOk, checksBad);
                telemetry.addData("Servo", "%s", LR1Hardware.pwmState(hw.blocker));
                if (cycle >= p.get("cycles")) {
                    telemetry.addLine("BL1 (b) " + passFail(checksBad == 0) + ": " + cycle + " cycles, "
                            + "now measure the pin-nose wear (<= 0.5 mm) and check the springs.");
                }
                showParams(p);
                telemetry.addData("Log", log.status());
                telemetry.update();
            }
            sleep(2);
        }
        hw.blocker.setPosition(p.get("blockPos"));         // BLOCK first, always
        log.row(clock.seconds(), cycle, "BLOCK (stop)", p.get("blockPos"), "", loaded ? 1 : 0, "");
        log.close();
    }
}
