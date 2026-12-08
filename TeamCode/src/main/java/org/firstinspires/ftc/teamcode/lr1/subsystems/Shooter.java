package org.firstinspires.ftc.teamcode.lr1.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.logic.FlywheelController;
import org.firstinspires.ftc.teamcode.lr1.logic.ReadyGate;
import org.firstinspires.ftc.teamcode.lr1.logic.ShooterGuard;

/**
 * Flywheel: software velocity control ({@link FlywheelController}, battery compensated) and the SOFTWARE_PLAN
 * readiness rule (1.5 % for 60 ms). Belt 1:1, so motor RPM = flywheel RPM. Call {@link #update} every loop.
 * Protected: the target is capped at LR1Config.SHOOTER_MAX_RPM, and {@link ShooterGuard} stops the motor (latched)
 * when it gets power > 0.5 for 0.5 s but turns < 10 % of the target (or backwards), or draws > 8 A for 1 s (current
 * read every 5th loop, EVERY loop while the guard watches a no-speed window: it classifies the fault - 8 Dec,
 * {@link ShooterGuard.Diagnosis}). {@link #resetFault(double)} (Y) re-arms the guard: the flywheel spins up again at once
 * when it is still commanded (after reseating a cable, no OpMode restart) - review: only with a fault LATCHED, at
 * most ShooterGuard.maxRearms (3) times per OpMode run (clears never give them back), and any fault only
 * ShooterGuard.rearmPauseS (5 s) after it tripped; only Y re-arms (B turns the flywheel off, uses no re-arm): repeated Y taps can never keep a stalled flywheel powered.
 */
public class Shooter {

    private final DcMotorEx motor;
    public final FlywheelController controller = new FlywheelController();
    private final ReadyGate gate = new ReadyGate();
    private final ShooterGuard guard = new ShooterGuard();
    private double targetRpm = 0, lastT = Double.NaN, lastAmps = Double.NaN, heldAmps = Double.NaN;
    private long updates = 0;
    private boolean ready = false;

    public Shooter(DcMotorEx motor) {
        this.motor = motor;
        gate.tolFrac = LR1Config.SHOOTER_READY_TOL;
        gate.tolAbs = LR1Config.SHOOTER_READY_TOL_ABS_RPM;
        gate.holdS = LR1Config.SHOOTER_READY_HOLD_S;
    }

    public boolean present() {
        return motor != null;
    }

    /** clamped to 0 .. LR1Config.SHOOTER_MAX_RPM */
    public void setTargetRpm(double rpm) {
        double r = Math.max(0, Math.min(LR1Config.SHOOTER_MAX_RPM, rpm));
        if (r != targetRpm) {
            gate.reset();
            ready = false;
        }
        targetRpm = r;
        if (targetRpm == 0) {
            controller.reset();
        }
    }

    public double targetRpm() {
        return targetRpm;
    }

    /** (+ 0.0: a still flywheel reads 0, never "-0") */
    public static double ticksToRpm(double ticksPerS) {
        return ticksPerS * 60.0 / LR1Config.TICKS_6000 + 0.0;
    }

    public static double rpmToTicks(double rpm) {
        return rpm * LR1Config.TICKS_6000 / 60.0;
    }

    public double rpm() {
        return motor == null ? Double.NaN : ticksToRpm(motor.getVelocity());
    }

    /** @return power sent (0 once faulted) */
    public double update(double t, double volts) {
        if (motor == null) {
            return 0;
        }
        double dt = Double.isNaN(lastT) ? 0 : t - lastT;
        lastT = t;
        double vel = motor.getVelocity();
        double p = controller.update(dt, rpmToTicks(targetRpm), vel, volts);
        // current costs one hub command: every 5th loop is enough for a 1 s rule; every loop while the guard watches
        // a no-speed window (the fault diagnosis: power cable / encoder cable / jam)
        boolean read = targetRpm > 0 && !guard.faulted() && (updates++ % 5 == 0 || guard.watching());
        lastAmps = read ? LR1Hardware.amps(motor) : Double.NaN;
        if (read) {
            heldAmps = lastAmps;
        } else if (targetRpm <= 0) {
            heldAmps = Double.NaN;
        }
        p = guard.update(t, p, ticksToRpm(vel), targetRpm, lastAmps);
        LR1Hardware.power(motor, p);
        ready = !guard.faulted() && gate.update(t, ticksToRpm(vel), targetRpm);
        return p;
    }

    public boolean ready() {
        return ready;
    }

    public boolean faulted() {
        return guard.faulted();
    }

    public String faultReason() {
        return guard.reason();
    }

    /** why it faulted (NONE = no fault) */
    public ShooterGuard.Diagnosis diagnosis() {
        return guard.diagnosis();
    }

    /**
     * The last motor current read while powered (A; held between reads, NaN while off / before the first read). After
     * a fault: the current the diagnosis was made from.
     */
    public double amps() {
        return guard.faulted() ? guard.faultAmps() : heldAmps;
    }

    /** why a Y now would NOT re-arm the latched fault (null = it would / no fault): {@link ShooterGuard#rearmRefusal} */
    public String rearmRefusal(double t) {
        return guard.rearmRefusal(t);
    }

    /** driver acknowledged the fault (Y / B after a fix): {@link ShooterGuard#rearm}; true = re-armed */
    public boolean resetFault(double t) {
        return guard.rearm(t);
    }

    /** a NEW operator-started test run (component test): the guard starts clean, no re-arm budget used */
    public void resetForNewTest() {
        guard.reset();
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
