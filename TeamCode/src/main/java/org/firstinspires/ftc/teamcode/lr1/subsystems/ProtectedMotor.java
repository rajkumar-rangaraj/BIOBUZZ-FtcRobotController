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
    /**
     * rounds 21 / 22: with the reading - the COMMANDED power then, when it was read and when the output segment it was
     * read in started (the command changed, or the guarded output went from zero to nonzero / back: a retry), both
     * stamped with {@link #clock} at the I/O itself; and whether the guard tapered because of it
     */
    private double lastCmd = 0, segSince = Double.NaN, lastAmpsCmd = 0, lastAmpsT = Double.NaN,
            lastAmpsSegT0 = Double.NaN;
    private boolean lastAmpsTaper = false;
    /** a monotonic clock (s) for the I/O stamps */
    public java.util.function.DoubleSupplier clock = () -> System.nanoTime() * 1e-9;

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
        lastAmpsT = clock.getAsDouble();                     // read NOW (after the reads)
        lastAmpsPower = lastOut;                             // current + speed above: under the previous output
        lastAmpsVel = vel;
        lastAmpsCmd = lastCmd;                               // ... the command in effect then (before any taper)
        lastAmpsSegT0 = segSince;                            // ... in the output segment that started then
        double prevOut = lastOut;
        lastOut = guard.update(t, cmd, lastAmps, vel);
        lastAmpsTaper = guard.state() == MotorGuard.State.TAPER;   // the guard tapered because of this reading
        LR1Hardware.power(motor, lastOut);
        double writeT = clock.getAsDouble();                 // written NOW
        if (cmd != lastCmd || (prevOut == 0) != (lastOut == 0) || Double.isNaN(segSince)) {
            segSince = writeT;                               // a new command, or a retry / a stop: a new segment
        }
        lastCmd = cmd;
        return lastOut;
    }

    public void stop() {
        LR1Hardware.power(motor, 0);
        lastOut = 0;
        if (lastCmd != 0) {
            lastCmd = 0;
            segSince = Double.NaN;
        }
    }

    /** the commanded power when {@link #lastAmps()} was read (the guard may have tapered what was applied) */
    public double lastAmpsCmd() {
        return lastAmpsCmd;
    }

    /** the time {@link #lastAmps()} was read ({@link #clock}) */
    public double lastAmpsT() {
        return lastAmpsT;
    }

    /** when the output segment of that reading started ({@link #clock}; NaN = unknown) */
    public double lastAmpsSegT0() {
        return lastAmpsSegT0;
    }

    /** the guard is tapering the output now (current above its taper level) */
    public boolean tapering() {
        return guard.state() == MotorGuard.State.TAPER;
    }

    /** the guard tapered because of {@link #lastAmps()} (paired with that reading's command / power) */
    public boolean lastAmpsTaper() {
        return lastAmpsTaper;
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
