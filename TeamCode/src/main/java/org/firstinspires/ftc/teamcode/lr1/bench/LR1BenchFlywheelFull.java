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

/**
 * Stand-alone bench test: the 6000 RPM flywheel motor on its own, at FULL power (open loop).
 * Uses the configured motor on port 0 (any name in the Driver Station config; if both hubs have a port-0 motor, pick
 * with the D-pad during INIT). A ramps up to full power over 1.5 s, B stops (coasts), X flips the direction (only while
 * stopped). Safety: auto-stop after 60 s, stall stop (> 9 A for 1 s after spin-up), always stops on STOP.
 * Guards on the flywheel and belt, hands and loose wires clear before pressing A.
 */
@Disabled // 11 Dec OpMode cleanup: old shooter bench, done
@TeleOp(name = "LR1 Flywheel 6000 FULL SPEED (port 0)", group = "LR1 Bench")
public class LR1BenchFlywheelFull extends LinearOpMode {
    static final double TICKS_PER_REV = 28.0;    // goBILDA 6000 RPM (1:1) encoder at the motor shaft
    static final double RAMP_S = 1.5;
    static final double MAX_RUN_S = 60.0;
    static final double STALL_AMPS = 9.0, STALL_S = 1.0, STALL_IGNORE_S = 2.0;

    @Override
    public void runOpMode() {
        DcMotorEx m = findMotor();
        if (m == null) {
            telemetry.addLine("NO MOTOR FOUND. In the Driver Station config add a motor on");
            telemetry.addLine("Control Hub motor port 0 (type goBILDA 5202/3/4, any name), save, restart.");
            telemetry.update();
            waitForStart();
            return;
        }
        String name = hardwareMap.getNamesOf(m).iterator().next();
        // any motor may be on that bench port (the turret too): a reset encoder breaks the carried turret zero
        org.firstinspires.ftc.teamcode.lr1.logic.TurretZeroMemory.invalidate();
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // coast: no braking shock on the belt
        m.setPower(0);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        telemetry.addData("Motor", "%s (port %d)", name, m.getPortNumber());
        telemetry.addLine("A = full speed   B = stop   X = flip direction (stopped)");
        telemetry.addLine("Guards on, hands clear!");
        telemetry.update();
        waitForStart();

        boolean running = false, lastX = false;
        double target = 0, power = 0, maxRpm = 0, amps = 0;
        ElapsedTime runT = new ElapsedTime(), loopT = new ElapsedTime(), stallT = new ElapsedTime();
        String note = "";
        int loops = 0;
        try {
            while (opModeIsActive()) {
                double dt = loopT.seconds();
                loopT.reset();
                if (gamepad1.a && !running) {
                    running = true;
                    target = 1.0;
                    runT.reset();
                    maxRpm = 0;
                    note = "";
                }
                if (gamepad1.b && running) {
                    running = false;
                    note = "stopped (B)";
                }
                if (gamepad1.x && !lastX && !running && power == 0) {
                    m.setDirection(m.getDirection() == DcMotorSimple.Direction.FORWARD
                            ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
                }
                lastX = gamepad1.x;

                if (running && runT.seconds() > MAX_RUN_S) {
                    running = false;
                    note = "auto-stop after 60 s";
                }
                if (loops++ % 5 == 0) amps = m.getCurrent(CurrentUnit.AMPS);
                if (running && runT.seconds() > STALL_IGNORE_S && amps > STALL_AMPS) {
                    if (stallT.seconds() > STALL_S) {
                        running = false;
                        note = String.format("STALL STOP: %.1f A - check the flywheel turns freely", amps);
                    }
                } else {
                    stallT.reset();
                }

                if (running) {
                    power = Math.min(target, power + dt / RAMP_S);
                } else {
                    power = 0;
                }
                m.setPower(power);

                double rpm = m.getVelocity() / TICKS_PER_REV * 60.0;
                maxRpm = Math.max(maxRpm, Math.abs(rpm));
                telemetry.addData("Motor", "%s (port %d)  %s", name, m.getPortNumber(), m.getDirection());
                telemetry.addData("State", running ? "RUNNING" : "STOPPED");
                telemetry.addData("Power", "%.2f", power);
                telemetry.addData("Speed", "%.0f RPM (max %.0f)  [no-load ~6000 at 12 V]", rpm, maxRpm);
                telemetry.addData("Current", "%.1f A", amps);
                telemetry.addData("Battery", "%.2f V", battery.getVoltage());
                if (running) telemetry.addData("Run time", "%.0f / %.0f s", runT.seconds(), MAX_RUN_S);
                if (!note.isEmpty()) telemetry.addLine(note);
                telemetry.addLine("A = full speed   B = stop   X = flip direction (stopped)");
                telemetry.update();
            }
        } finally {
            m.setPower(0);
        }
    }

    private DcMotorEx findMotor() {
        java.util.List<DcMotorEx> port0 = new java.util.ArrayList<>();
        for (DcMotorEx m : hardwareMap.getAll(DcMotorEx.class)) {
            if (m.getPortNumber() == 0) port0.add(m);
        }
        if (port0.isEmpty()) return null;
        int i = 0;
        boolean last = false;
        // several port-0 motors (Control Hub + Expansion Hub): pick with the D-pad during INIT
        while (port0.size() > 1 && !isStarted() && !isStopRequested()) {
            boolean press = gamepad1.dpad_left || gamepad1.dpad_right;
            if (press && !last) i = (i + 1) % port0.size();
            last = press;
            DcMotorEx m = port0.get(i);
            telemetry.addLine("More than one motor on port 0 - D-pad left/right to choose:");
            telemetry.addData("Selected", "%s", hardwareMap.getNamesOf(m).iterator().next());
            telemetry.addData("Where", "%s", m.getConnectionInfo());
            telemetry.addLine("Then press START (A starts the motor after that).");
            telemetry.update();
            sleep(50);
        }
        return port0.get(i);
    }
}
