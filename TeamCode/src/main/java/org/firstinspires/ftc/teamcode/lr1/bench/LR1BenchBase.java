package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.logic.TunableParams;

import java.util.ArrayList;
import java.util.List;

/**
 * Shared bench-test plumbing: hardware with a clear "MISSING device" screen, throttled telemetry (the loop runs as
 * fast as it can; the screen is refreshed 10 x per second), A / B questions, D-pad parameter editing, loop rate.
 */
public abstract class LR1BenchBase extends LinearOpMode {
    protected LR1Hardware hw;
    protected final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime screen = new ElapsedTime();
    private long loops = 0;
    private double rateT0 = 0, loopHz = 0;

    /**
     * Every LR1 bench / test OpMode ends through here: on a normal stop, an early return and an exception alike the
     * feed stops first and the blocker goes to BLOCK ({@link LR1Hardware#stopAll()}).
     */
    @Override
    public final void runOpMode() {
        try {
            runBench();
        } finally {
            if (hw != null) {
                hw.stopAll();
            }
        }
    }

    /** the OpMode body (instead of runOpMode) */
    protected abstract void runBench();

    /** builds the hardware; if a REQUIRED device name is missing, shows how to fix it and returns false */
    protected boolean setUp(String title, String... required) {
        hw = new LR1Hardware(hardwareMap);
        telemetry.setMsTransmissionInterval(100);
        List<String> miss = new ArrayList<>();
        for (String name : required) {
            if (hw.missing.contains(name)) {
                miss.add(name);
            }
        }
        if (!miss.isEmpty()) {
            while (!isStopRequested()) {
                telemetry.addLine(title);
                telemetry.addLine("MISSING in the active configuration: " + String.join(", ", miss));
                telemetry.addLine("Add it with EXACTLY that name (docs/BENCH_TESTS.md 'Bench configuration'),");
                telemetry.addLine("or check the device type (kicker = Continuous Rotation Servo).");
                for (String w : hw.warnings) {
                    telemetry.addLine("! " + w);
                }
                telemetry.update();
                sleep(100);
            }
            return false;
        }
        return true;
    }

    protected void showIntro(String... lines) {
        while (!isStarted() && !isStopRequested()) {
            for (String l : lines) {
                telemetry.addLine(l);
            }
            telemetry.addData("Found", String.join(", ", hw.found));
            telemetry.addData("Not configured", hw.missingText());
            for (String w : hw.warnings) {
                telemetry.addLine("! " + w);
            }
            telemetry.addData("Battery", "%.2f V", hw.volts());
            telemetry.update();
            sleep(50);
        }
        clock.reset();
        rateT0 = 0;
    }

    /** true about 10 x per second: build + send the screen only then */
    protected boolean screenDue() {
        loops++;
        double t = clock.seconds();
        if (t - rateT0 >= 1.0) {
            loopHz = loops / (t - rateT0);
            loops = 0;
            rateT0 = t;
        }
        if (screen.milliseconds() >= 100) {
            screen.reset();
            return true;
        }
        return false;
    }

    protected double loopHz() {
        return loopHz;
    }

    /** D-pad UP / DOWN select, LEFT / RIGHT change; returns true if a value changed */
    protected boolean tune(TunableParams p) {
        if (gamepad1.dpadUpWasPressed()) {
            p.prev();
        }
        if (gamepad1.dpadDownWasPressed()) {
            p.next();
        }
        if (gamepad1.dpadRightWasPressed()) {
            p.inc();
            return true;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            p.dec();
            return true;
        }
        return false;
    }

    protected void showParams(TunableParams p) {
        telemetry.addLine("-- D-pad UP/DOWN select, LEFT/RIGHT change --");
        for (String l : p.lines()) {
            telemetry.addLine(l);
        }
    }

    /** waits for A (true) or B (false); motors keep their last power - stop them first if needed */
    protected boolean ask(String... question) {
        gamepad1.aWasPressed();
        gamepad1.bWasPressed();
        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) {
                return true;
            }
            if (gamepad1.bWasPressed()) {
                return false;
            }
            for (String q : question) {
                telemetry.addLine(q);
            }
            telemetry.addLine("A / Cross = YES      B / Circle = NO");
            telemetry.update();
            sleep(20);
        }
        return false;
    }

    protected void pause(double seconds, String message) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < seconds) {
            telemetry.addLine(message);
            telemetry.update();
            sleep(20);
        }
    }

    protected static String passFail(boolean ok) {
        return ok ? "PASS" : "FAIL";
    }
}
