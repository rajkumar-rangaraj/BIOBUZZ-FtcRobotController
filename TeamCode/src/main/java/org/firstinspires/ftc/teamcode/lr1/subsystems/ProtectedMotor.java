package org.firstinspires.ftc.teamcode.lr1.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.logic.MotorGuard;

/**
 * A motor behind the SOFTWARE_PLAN motor protection ({@link MotorGuard}: taper, current cut-off, stall stop, JAM).
 * Used for the indexer / rollers in matches and for every motor in the component tests. Call {@link #set} every loop.
 */
public class ProtectedMotor {
    public final String name;
    private final DcMotorEx motor;
    public final MotorGuard guard = new MotorGuard();
    private double lastAmps = Double.NaN, lastOut = 0, lastAmpsPower = 0, lastAmpsVel = Double.NaN;

    public ProtectedMotor(String name, DcMotorEx motor) {
        this.name = name;
        this.motor = motor;
    }

    /** test settings: cut at once (no retry) above cutoffA */
    public static ProtectedMotor forTest(String name, DcMotorEx motor, double cutoffA) {
        ProtectedMotor m = new ProtectedMotor(name, motor);
        m.guard.cutoffA = cutoffA;
        m.guard.taperA = cutoffA * 0.9;
        m.guard.cutoffS = 0.1;
        m.guard.retries = 0;
        return m;
    }

    public boolean present() {
        return motor != null;
    }

    /**
     * @param t        time (s)
     * @param cmd      wanted power
     * @param readAmps read the current this loop (one extra hub command; without it only the stall rule works)
     * @return power really sent
     */
    public double set(double t, double cmd, boolean readAmps) {
        if (motor == null) {
            return 0;
        }
        double vel = motor.getVelocity();
        lastAmps = readAmps ? LR1Hardware.amps(motor) : Double.NaN;
        lastAmpsPower = lastOut;                             // current + speed above: under the previous output
        lastAmpsVel = vel;
        lastOut = guard.update(t, cmd, lastAmps, vel);
        LR1Hardware.power(motor, lastOut);
        return lastOut;
    }

    public void stop() {
        LR1Hardware.power(motor, 0);
        lastOut = 0;
    }

    public boolean jammed() {
        return guard.state() == MotorGuard.State.JAM;
    }

    public double ticks() {
        return motor == null ? Double.NaN : motor.getCurrentPosition();
    }

    public double vel() {
        return motor == null ? Double.NaN : motor.getVelocity();
    }

    public double lastAmps() {
        return lastAmps;
    }

    public double lastOut() {
        return lastOut;
    }

    /** the speed read together with {@link #lastAmps()} (same loop, same applied output) */
    public double lastAmpsVel() {
        return lastAmpsVel;
    }

    /** the output that was applied when {@link #lastAmps()} was read (the one before the last write) */
    public double lastAmpsPower() {
        return lastAmpsPower;
    }

    public DcMotorEx motor() {
        return motor;
    }
}
