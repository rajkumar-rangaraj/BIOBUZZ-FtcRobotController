package org.firstinspires.ftc.teamcode.lr1.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.logic.FlywheelController;
import org.firstinspires.ftc.teamcode.lr1.logic.ReadyGate;

/**
 * Flywheel: software velocity control ({@link FlywheelController}, battery compensated) and the SOFTWARE_PLAN
 * readiness rule (1.5 % for 60 ms). Belt 1:1, so motor RPM = flywheel RPM. Call {@link #update} every loop.
 */
public class Shooter {
    private final DcMotorEx motor;
    public final FlywheelController controller = new FlywheelController();
    private final ReadyGate gate = new ReadyGate();
    private double targetRpm = 0, lastT = Double.NaN;
    private boolean ready = false;

    public Shooter(DcMotorEx motor) {
        this.motor = motor;
        gate.tolFrac = LR1Config.SHOOTER_READY_TOL;
        gate.holdS = LR1Config.SHOOTER_READY_HOLD_S;
    }

    public boolean present() {
        return motor != null;
    }

    public void setTargetRpm(double rpm) {
        if (rpm != targetRpm) {
            gate.reset();
            ready = false;
        }
        targetRpm = Math.max(0, rpm);
        if (targetRpm == 0) {
            controller.reset();
        }
    }

    public double targetRpm() {
        return targetRpm;
    }

    public static double ticksToRpm(double ticksPerS) {
        return ticksPerS * 60.0 / LR1Config.TICKS_6000;
    }

    public static double rpmToTicks(double rpm) {
        return rpm * LR1Config.TICKS_6000 / 60.0;
    }

    public double rpm() {
        return motor == null ? Double.NaN : ticksToRpm(motor.getVelocity());
    }

    /** @return power sent */
    public double update(double t, double volts) {
        if (motor == null) {
            return 0;
        }
        double dt = Double.isNaN(lastT) ? 0 : t - lastT;
        lastT = t;
        double vel = motor.getVelocity();
        double p = controller.update(dt, rpmToTicks(targetRpm), vel, volts);
        LR1Hardware.power(motor, p);
        ready = gate.update(t, ticksToRpm(vel), targetRpm);
        return p;
    }

    public boolean ready() {
        return ready;
    }

    public void stop() {
        setTargetRpm(0);
        LR1Hardware.power(motor, 0);
        lastT = Double.NaN;
    }

    public DcMotorEx motor() {
        return motor;
    }
}
