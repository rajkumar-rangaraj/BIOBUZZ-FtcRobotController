package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

/**
 * 5 Dec: drivetrain friction per wheel, NO load (robot on its side / on blocks, wheels touch NOTHING). PLAY, then A:
 * each wheel ALONE at raw power (no speed control) +0.3, -0.3, +0.6, -0.6 for {@value #STEP_S} s; the mean speed and
 * current of the last {@value #MEAN_S} s of every step go to the screen and to /sdcard/lr1/wheelfriction_*.csv.
 * Same power -> a wheel with more friction turns SLOWER and draws MORE current. BACK = stop.
 */
@Disabled // 11 Dec OpMode cleanup: drive diagnosis done
@TeleOp(name = "LR1 Wheel Friction Test (wheels in the air)", group = "LR1 Bench")
public class LR1BenchWheelFriction extends LinearOpMode {
    static final double STEP_S = 2.5, MEAN_S = 1.5;
    static final double[] POWERS = {0.3, -0.3, 0.6, -0.6};

    @Override
    public void runOpMode() {
        String[] names = {LR1Config.FL, LR1Config.BL, LR1Config.FR, LR1Config.BR};
        DcMotorSimple.Direction[] dirs = {DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.REVERSE,
                DcMotorSimple.Direction.REVERSE, DcMotorSimple.Direction.FORWARD};   // as LR1Hardware: + = forward
        DcMotorEx[] m = new DcMotorEx[4];
        for (int i = 0; i < 4; i++) {
            try {
                m[i] = hardwareMap.get(DcMotorEx.class, names[i]);
                m[i].setDirection(dirs[i]);
                m[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                m[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                m[i].setPower(0);
            } catch (Exception e) {
                m[i] = null;
            }
        }
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();
        String[] result = new String[4];
        telemetry.addLine("Wheels must touch NOTHING (robot on its side / on blocks). PLAY, then press A.");
        telemetry.update();
        waitForStart();
        while (opModeIsActive() && !gamepad1.a) {
            telemetry.addLine("Wheels in the air? Press A to start (about 40 s). BACK stops.");
            telemetry.update();
            idle();
        }
        CsvLog log = new CsvLog("wheelfriction", "t", "wheel", "power", "vel", "amps", "volts");
        ElapsedTime clock = new ElapsedTime();
        try {
            for (int i = 0; i < 4 && opModeIsActive(); i++) {
                if (m[i] == null) {
                    result[i] = "MISSING";
                    continue;
                }
                StringBuilder sb = new StringBuilder();
                for (double p : POWERS) {
                    if (!opModeIsActive() || gamepad1.back) break;
                    m[i].setPower(p);
                    ElapsedTime st = new ElapsedTime();
                    double vSum = 0, aSum = 0;
                    int n = 0;
                    while (opModeIsActive() && !gamepad1.back && st.seconds() < STEP_S) {
                        double v = m[i].getVelocity(), a = m[i].getCurrent(CurrentUnit.AMPS), volts = battery.getVoltage();
                        log.row(clock.seconds(), names[i], p, v, a, volts);
                        if (st.seconds() >= STEP_S - MEAN_S) {
                            vSum += Math.abs(v);
                            aSum += a;
                            n++;
                        }
                        telemetry.addData("Running", "%s at %+.1f   %.0f t/s  %.2f A", names[i], p, v, a);
                        for (int k = 0; k < i; k++) telemetry.addData(names[k], result[k]);
                        telemetry.update();
                    }
                    m[i].setPower(0);
                    sb.append(String.format(java.util.Locale.US, "%+.1f: %4.0f t/s %.2f A   ", p, n > 0 ? vSum / n : 0,
                            n > 0 ? aSum / n : 0));
                    sleep(400);
                }
                result[i] = sb.toString();
            }
        } finally {
            for (DcMotorEx x : m) if (x != null) x.setPower(0);
            log.close();
        }
        while (opModeIsActive()) {
            telemetry.addLine("DONE - same power: slower + more current = more friction");
            for (int k = 0; k < 4; k++) telemetry.addData(names[k], result[k]);
            telemetry.addData("Log", log.status());
            telemetry.update();
            idle();
        }
    }
}
