package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;

import java.util.Locale;

/**
 * 5 Dec: straight-line check on the taped mat, CLASSIC encoder drive (no gyro): A = FORWARD {@value #TARGET_IN} in,
 * B = BACK the same. Every wheel gets the same encoder target and RUN_TO_POSITION at {@value #POWER} power; the
 * hub drives each wheel to its count and holds it there. Any other button (or BACK) during a run = STOP.
 * Results stay on the screen; every run is logged to /sdcard/lr1/straight_*.csv. If the robot does not end on the
 * tape although every wheel reached its count, the wheel size in TICKS_PER_IN needs a correction.
 */
@Disabled // 11 Dec OpMode cleanup: straight-drive diagnosis done
@TeleOp(name = "LR1 Straight Line Test (A fwd / B back)", group = "LR1 Bench")
public class LR1BenchStraightLine extends LinearOpMode {
    static final double TARGET_IN = 72.27;
    static final double TICKS_PER_IN = LR1Config.TICKS_435 / (Math.PI * 104.0 / 25.4);   // ~29.9
    static final double POWER = 0.4, TIMEOUT_S = 10.0;

    private LR1Hardware hw;
    private DcMotorEx[] wheels;                 // fl, fr, bl, br
    private final String[] names = {"FL", "FR", "BL", "BR"};
    private String last = "none yet";
    private int runNo = 0;
    private CsvLog log;

    @Override
    public void runOpMode() {
        hw = new LR1Hardware(hardwareMap);
        wheels = new DcMotorEx[]{hw.fl, hw.fr, hw.bl, hw.br};
        boolean ok = true;
        for (DcMotorEx w : wheels) ok &= w != null;
        telemetry.addLine("Put the robot on the START tape, square to the line.");
        telemetry.addLine("PLAY, then A = forward " + TARGET_IN + " in, B = back " + TARGET_IN + " in.");
        if (!ok) telemetry.addLine("A DRIVE MOTOR IS MISSING - fix the config first");
        telemetry.update();
        waitForStart();
        if (!ok) return;
        log = new CsvLog("straight", "run", "t", "dir", "target", "eFL", "eFR", "eBL", "eBR", "vFL", "vFR", "vBL", "vBR");
        boolean lastA = false, lastB = false;
        try {
            while (opModeIsActive()) {
                if (gamepad1.a && !lastA) run(+1);
                else if (gamepad1.b && !lastB) run(-1);
                lastA = gamepad1.a;
                lastB = gamepad1.b;
                telemetry.addLine("A = FORWARD " + TARGET_IN + " in   B = BACK " + TARGET_IN + " in");
                telemetry.addLine("Last run: " + last);
                telemetry.addData("Log", log.status());
                telemetry.update();
            }
        } finally {
            for (DcMotorEx w : wheels) {
                w.setPower(0);
                w.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            log.close();
        }
    }

    private boolean stopPressed(int dir) {
        return gamepad1.back || gamepad1.x || gamepad1.y || (dir > 0 && gamepad1.b) || (dir < 0 && gamepad1.a);
    }

    private void run(int dir) {
        runNo++;
        int target = (int) Math.round(dir * TARGET_IN * TICKS_PER_IN);
        for (DcMotorEx w : wheels) {
            w.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            w.setTargetPosition(target);
            w.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }
        for (DcMotorEx w : wheels) w.setPower(POWER);
        ElapsedTime clock = new ElapsedTime();
        String why = "done";
        while (opModeIsActive()) {
            hw.refresh();   // bulk-cached reads: fresh encoders every loop
            boolean busy = false;
            for (DcMotorEx w : wheels) busy |= w.isBusy();
            row(dir, target, clock.seconds());
            if (!busy) break;
            if (stopPressed(dir)) { why = "STOPPED by button"; break; }
            if (clock.seconds() > TIMEOUT_S) { why = "TIMEOUT"; break; }
            telemetry.addData(dir > 0 ? "FORWARD" : "BACK", "%.1f / %.2f in   (any other button = STOP)",
                    dir * avgTicks() / TICKS_PER_IN, TARGET_IN);
            telemetry.update();
        }
        double driveS = clock.seconds();
        for (DcMotorEx w : wheels) w.setPower(0);
        sleep(500);
        hw.refresh();
        row(dir, target, clock.seconds());
        StringBuilder wheelIn = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            wheelIn.append(String.format(Locale.US, "%s %.2f ", names[i], dir * wheels[i].getCurrentPosition() / TICKS_PER_IN));
        }
        last = String.format(Locale.US, "#%d %s %s: %.2f in by encoders (target %.2f), %.1f s, wheels: %s", runNo,
                dir > 0 ? "FORWARD" : "BACK", why, dir * avgTicks() / TICKS_PER_IN, TARGET_IN, driveS, wheelIn);
        for (DcMotorEx w : wheels) w.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void row(int dir, int target, double t) {
        log.row(runNo, t, dir, target, wheels[0].getCurrentPosition(), wheels[1].getCurrentPosition(),
                wheels[2].getCurrentPosition(), wheels[3].getCurrentPosition(), wheels[0].getVelocity(),
                wheels[1].getVelocity(), wheels[2].getVelocity(), wheels[3].getVelocity());
    }

    private double avgTicks() {
        double s = 0;
        for (DcMotorEx w : wheels) s += w.getCurrentPosition();
        return s / 4;
    }
}
