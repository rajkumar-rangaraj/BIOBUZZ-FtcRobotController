package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.logic.DriveRamp;
import org.firstinspires.ftc.teamcode.lr1.logic.HeadingHold;
import org.firstinspires.ftc.teamcode.lr1.logic.MecanumMix;
import org.firstinspires.ftc.teamcode.lr1.logic.StraightProfile;

import java.util.Locale;

/**
 * 5 Dec: straight-line check on the taped mat. A = drive FORWARD {@value #TARGET_IN} in, B = drive BACK the same.
 * Distance from the 4 drive encoders (Pinpoint not mounted); straight from the Control Hub gyro (HeadingHold) with
 * the speed-up ramp and hub speed control, as the TeleOps. Slows down over the last 15 in, then brakes.
 * Any other button (or BACK) during a run = STOP. Results stay on the screen; every run is logged to
 * /sdcard/lr1/straight_*.csv. Compare the robot with the tape: if the encoders say 72.3 in but the robot went less /
 * more, the wheel size in the code needs a correction (tell the programmers the tape distance).
 */
@TeleOp(name = "LR1 Straight Line Test (A fwd / B back)", group = "LR1 Bench")
public class LR1BenchStraightLine extends LinearOpMode {
    static final double TARGET_IN = 72.27;
    static final double TICKS_PER_IN = LR1Config.TICKS_435 / (Math.PI * 104.0 / 25.4);   // ~29.9
    static final double TIMEOUT_S = 10.0;

    private LR1Hardware hw;
    private DcMotorEx[] wheels;                 // MecanumMix order {FL, FR, BL, BR}
    private final String[] names = {"FL", "FR", "BL", "BR"};
    private String last = "none yet";
    private int runNo = 0;
    private CsvLog log;

    @Override
    public void runOpMode() {
        hw = new LR1Hardware(hardwareMap);
        hw.driveSpeedControl();
        wheels = new DcMotorEx[]{hw.fl, hw.fr, hw.bl, hw.br};
        boolean ok = true;
        for (DcMotorEx w : wheels) ok &= w != null;
        telemetry.addLine("Put the robot on the START tape, square to the line.");
        telemetry.addLine("PLAY, then A = forward " + TARGET_IN + " in, B = back " + TARGET_IN + " in.");
        if (!ok) telemetry.addLine("A DRIVE MOTOR IS MISSING - fix the config first");
        if (hw.gyro == null) telemetry.addLine("NO GYRO (imu) - it will drive without the straight hold");
        telemetry.update();
        waitForStart();
        if (!ok) return;
        log = new CsvLog("straight", "run", "t", "dir", "travelIn", "power", "headingDeg", "holdCcw",
                "eFL", "eFR", "eBL", "eBR", "vFL", "vFR", "vBL", "vBR");
        boolean lastA = false, lastB = false;
        try {
            while (opModeIsActive()) {
                hw.refresh();
                hw.gyroHeadingRad();   // keep integrating between runs
                if (gamepad1.a && !lastA) run(+1);
                else if (gamepad1.b && !lastB) run(-1);
                lastA = gamepad1.a;
                lastB = gamepad1.b;
                telemetry.addLine("A = FORWARD " + TARGET_IN + " in   B = BACK " + TARGET_IN + " in");
                telemetry.addLine("Last run: " + last);
                telemetry.addData("Gyro heading", "%.1f deg (left = +)", Math.toDegrees(hw.gyro == null ? 0 : hw.gyro.headingRad()));
                telemetry.addData("Log", log.status());
                telemetry.update();
            }
        } finally {
            stopWheels();
            log.close();
        }
    }

    private boolean anyStopButton(int dir) {
        return gamepad1.back || gamepad1.x || gamepad1.y || (dir > 0 && gamepad1.b) || (dir < 0 && gamepad1.a);
    }

    private void run(int dir) {
        runNo++;
        HeadingHold hold = new HeadingHold();
        DriveRamp ramp = new DriveRamp();
        StraightProfile profile = new StraightProfile();
        hw.refresh();
        int[] e0 = new int[4];
        for (int i = 0; i < 4; i++) e0[i] = wheels[i].getCurrentPosition();
        double h0 = hw.gyroHeadingRad(), maxDevDeg = 0;
        ElapsedTime clock = new ElapsedTime();
        String why = "done";
        double travel = 0;
        while (opModeIsActive()) {
            hw.refresh();
            double t = clock.seconds();
            double heading = hw.gyroHeadingRad();
            travel = dir * avgTicks(e0) / TICKS_PER_IN;
            double p = profile.power(travel, TARGET_IN);
            if (p == 0) break;
            if (anyStopButton(dir)) { why = "STOPPED by button"; break; }
            if (t > TIMEOUT_S) { why = "TIMEOUT"; break; }
            double rx = hold.update(t, heading, 0, true, 0.05);   // + = clockwise
            double[] w = ramp.apply(t, MecanumMix.mix(dir * p, 0, -rx));
            for (int i = 0; i < 4; i++) LR1Hardware.power(wheels[i], w[i]);
            double devDeg = Math.toDegrees(heading - h0);
            if (Double.isFinite(devDeg)) maxDevDeg = Math.abs(devDeg) > Math.abs(maxDevDeg) ? devDeg : maxDevDeg;
            log.row(runNo, t, dir, travel, p, devDeg, -rx, e(0, e0), e(1, e0), e(2, e0), e(3, e0),
                    wheels[0].getVelocity(), wheels[1].getVelocity(), wheels[2].getVelocity(), wheels[3].getVelocity());
            telemetry.addData(dir > 0 ? "FORWARD" : "BACK", "%.1f / %.2f in  power %.2f  heading %+.1f deg  (%s)",
                    travel, TARGET_IN, p, devDeg, hold.status());
            telemetry.addLine("Any other button = STOP");
            telemetry.update();
        }
        double driveS = clock.seconds();
        stopWheels();
        ElapsedTime settle = new ElapsedTime();
        while (opModeIsActive() && settle.seconds() < 0.6) {   // let it stop, keep the gyro running
            hw.refresh();
            hw.gyroHeadingRad();
        }
        hw.refresh();
        double endHeading = hw.gyroHeadingRad();
        travel = dir * avgTicks(e0) / TICKS_PER_IN;
        StringBuilder wheelIn = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            wheelIn.append(String.format(Locale.US, "%s %.1f ", names[i], dir * e(i, e0) / TICKS_PER_IN));
        }
        last = String.format(Locale.US, "#%d %s %s: %.2f in by encoders (target %.2f), %.1f s, heading change %+.1f deg"
                        + " (max %+.1f), wheels: %s", runNo, dir > 0 ? "FORWARD" : "BACK", why, travel, TARGET_IN, driveS,
                Math.toDegrees(endHeading - h0), maxDevDeg, wheelIn);
        log.row(runNo, clock.seconds(), dir, travel, 0, Math.toDegrees(endHeading - h0), 0, e(0, e0), e(1, e0), e(2, e0),
                e(3, e0), 0, 0, 0, 0);
    }

    private int e(int i, int[] e0) {
        return wheels[i].getCurrentPosition() - e0[i];
    }

    private double avgTicks(int[] e0) {
        double s = 0;
        for (int i = 0; i < 4; i++) s += e(i, e0);
        return s / 4;
    }

    private void stopWheels() {
        if (wheels == null) return;
        for (DcMotorEx w : wheels) LR1Hardware.power(w, 0);
    }
}
