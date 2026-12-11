package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

/**
 * 5 Dec (team: "how do we find the gear ratio of every wheel?"): turn each wheel BY HAND, the screen shows how many
 * MOTOR output turns that was. Drive motors are FLOAT + RUN_WITHOUT_ENCODER with power 0 (nothing fights the hand).
 * 10 wheel turns at 1:1 = 10.00 motor turns (= 3845 counts of the 435 RPM motor, 384.5 per output turn).
 * A = set all counters to 0. Nothing is powered.
 */
@Disabled // 11 Dec OpMode cleanup: drive diagnosis done
@TeleOp(name = "LR1 Wheel Ratio Check (turn by hand)", group = "LR1 Bench")
public class LR1BenchWheelRatio extends LinearOpMode {
    @Override
    public void runOpMode() {
        String[] names = {LR1Config.FL, LR1Config.FR, LR1Config.BL, LR1Config.BR};
        DcMotorEx[] m = new DcMotorEx[4];
        double[] zero = new double[4];
        for (int i = 0; i < 4; i++) {
            try {
                m[i] = hardwareMap.get(DcMotorEx.class, names[i]);
                m[i].setPower(0);
                m[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                m[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                zero[i] = m[i].getCurrentPosition();
            } catch (Exception e) {
                m[i] = null;
            }
        }
        double perTurn = LR1Config.TICKS_435;
        boolean lastA = false;
        while (!isStopRequested()) {
            if (gamepad1.a && !lastA) {
                for (int i = 0; i < 4; i++) {
                    if (m[i] != null) zero[i] = m[i].getCurrentPosition();
                }
            }
            lastA = gamepad1.a;
            telemetry.addLine("Robot ON BLOCKS. Tape mark on the wheel. A = zero all.");
            telemetry.addLine("Turn ONE wheel exactly 10 turns by hand -> its line should say 10.00 (1:1)");
            for (int i = 0; i < 4; i++) {
                if (m[i] == null) {
                    telemetry.addData(names[i], "MISSING");
                } else {
                    double c = m[i].getCurrentPosition() - zero[i];
                    telemetry.addData(names[i], "%7.0f counts = %6.2f motor turns", c, Math.abs(c) / perTurn);
                }
            }
            telemetry.update();
            idle();
        }
    }
}
