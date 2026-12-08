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
    /** v17 only: forward current cap judged on THIS write's fresh read (capA NaN = off, the default) */
    public final org.firstinspires.ftc.teamcode.lr1.logic.ForwardCap fwdCap =
            new org.firstinspires.ftc.teamcode.lr1.logic.ForwardCap();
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
    /**
     * round 23: the speed and the current of a reading must be acquired together. With bulk caching the speed is the
     * cached bulk read: {@link #freshen} (clear the hub's bulk cache) makes the speed read right before the current
     * fresh; else {@link #velCacheTime} tells when the cached speed was read. A pair more than maxSkewS apart has no
     * speed (NaN: not used for grip judgements). Both null = the speed is read now (no cache).
     */
    public Runnable freshen = null;
    public java.util.function.DoubleSupplier velCacheTime = null;
    public double maxSkewS = 0.010;
    private double lastSkewS = 0;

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
        if (readAmps && freshen != null) {
            freshen.run();                                   // the speed below: a fresh bulk read, not the loop's
        }
        double velT = freshen == null && velCacheTime != null ? velCacheTime.getAsDouble() : clock.getAsDouble();
        double vel = motor.getVelocity();
        lastAmps = readAmps ? LR1Hardware.amps(motor) : Double.NaN;
        lastAmpsT = clock.getAsDouble();                     // read NOW (after the reads)
        lastAmpsPower = lastOut;                             // current + speed above: under the previous output
        lastSkewS = lastAmpsT - velT;
        lastAmpsVel = readAmps && lastSkewS > maxSkewS ? Double.NaN : vel;   // a skewed pair: no paired speed
        lastAmpsCmd = lastCmd;                               // ... the command in effect then (before any taper)
        lastAmpsSegT0 = segSince;                            // ... in the output segment that started then
        double prevOut = lastOut;
        double capped = fwdCap.apply(t, cmd, lastAmps, lastAmpsPower);   // capA NaN (v12.1): = cmd
        lastOut = guard.update(t, capped, lastAmps, vel);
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

    /** how far apart (s) the speed and the current of the last reading were acquired */
    public double lastSkewS() {
        return lastSkewS;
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
