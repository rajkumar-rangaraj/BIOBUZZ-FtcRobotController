package org.firstinspires.ftc.teamcode.lr1.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.logic.StillWait;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretGuard;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretZeroMemory;

/**
 * The turret motor behind the v13 software limits. Every power goes through {@link TurretMath#limitPower} and the
 * {@link TurretGuard}; nothing moves until the encoder has been zeroed on the alignment mark ({@link #zeroOnMark},
 * turret turned there by hand, = TurretMath.MARK_DEG = 0 = shooter over the intake since 13 Dec).
 */
public class Turret {
    /**
     * bench / wiring check with the turret NOT zeroed (only with the explicit LB + RB "turret-free" chord): this much
     * encoder travel either way from the INIT position. Small, because the INIT position is unknown on an assembled
     * robot and nothing mechanical stops the turret.
     */
    public static final double UNZEROED_RANGE_DEG = 20.0;
    public static final double UNZEROED_POWER = 0.15;

    private final DcMotorEx motor;
    private final TurretGuard guard = new TurretGuard();
    private final double initTicks;
    private boolean zeroed = false, carried = false, zeroSettling = false;
    private double lastPower = 0, lastAmps = Double.NaN;

    /**
     * The encoder is not reset at INIT: a zero made earlier in this power cycle (e.g. in AUTO) is carried over when the
     * encoder still reads where it was last seen ({@link TurretZeroMemory}).
     */
    public Turret(DcMotorEx motor) {
        this.motor = motor;
        this.initTicks = motor == null ? 0 : motor.getCurrentPosition();
        carried = motor != null && TurretZeroMemory.carryOver(initTicks);
        zeroed = carried;
    }

    public boolean present() {
        return motor != null;
    }

    /** the zero came from an earlier OpMode of this power cycle (AUTO) */
    public boolean zeroCarried() {
        return carried && zeroed;
    }

    /**
     * The turret is ON the alignment mark right now (turned there by hand, motor at 0). Review 4 #3: with MANUAL bulk
     * caching every encoder read in the rest of this loop would still return the PRE-reset count (the guard would store
     * it and see the real ~0 next loop as a JUMP), so the cache is cleared here ({@code refresh} =
     * LR1Hardware::refresh, null = no bulk cache) and the next {@link #drive} / {@link #seek} / {@link #stop} call
     * (= the rest of this loop) only sends power 0 - no guard sample, no remembered reading.
     */
    public void zeroOnMark(Runnable refresh) {
        if (motor == null) {
            return;
        }
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        guard.reset();
        zeroed = true;
        carried = false;
        zeroSettling = true;
        TurretZeroMemory.zeroed();
        if (refresh != null) {
            refresh.run();
        }
    }

    /** true right after {@link #zeroOnMark} until the next drive / seek / stop call (that loop is skipped) */
    public boolean zeroSettling() {
        return zeroSettling;
    }

    /** the loop of a zero: power 0 only (the encoder reads of this loop may be stale); true = skipped */
    private boolean skipZeroLoop() {
        if (!zeroSettling) {
            return false;
        }
        zeroSettling = false;
        LR1Hardware.power(motor, 0);
        lastPower = 0;
        lastAmps = Double.NaN;
        return true;
    }

    public boolean zeroed() {
        return zeroed;
    }

    public double ticks() {
        return motor == null ? Double.NaN : motor.getCurrentPosition();
    }

    public double deg() {
        return zeroed && motor != null ? TurretMath.ticksToDeg(motor.getCurrentPosition()) : Double.NaN;
    }

    public double velDegS() {
        return motor == null ? Double.NaN : motor.getVelocity() / TurretMath.TICKS_PER_DEG;
    }

    /**
     * Call every loop.
     *
     * @param t         time (s)
     * @param wanted    power (+ = angle up)
     * @param readAmps  read the motor current this loop (one extra hub command)
     * @return the power really sent
     */
    public double drive(double t, double wanted, boolean readAmps) {
        if (motor == null) {
            return 0;
        }
        if (!zeroed) {
            motor.setPower(0);
            lastPower = 0;
            return 0;
        }
        if (skipZeroLoop()) {
            return 0;
        }
        double deg = deg();
        lastAmps = readAmps ? LR1Hardware.amps(motor) : Double.NaN;
        double p = TurretMath.limitPower(deg, wanted, velDegS());
        double ticks = motor.getCurrentPosition();
        p = guard.update(t, p, ticks, lastAmps, deg);
        TurretGuard.Fault f = guard.fault();
        if (f == TurretGuard.Fault.JUMP || f == TurretGuard.Fault.LIMIT || f == TurretGuard.Fault.ENCODER) {
            // the next OpMode must not trust this zero (ENCODER: the turret may have moved without counting)
            TurretZeroMemory.invalidate();
        } else {
            TurretZeroMemory.remember(ticks);
        }
        LR1Hardware.power(motor, p);
        lastPower = p;
        return p;
    }

    /** P seek toward a target POSITION (clamped to the soft limits, never wrapped: aim via TurretMath.legalAim), same safety as {@link #drive} */
    public double seek(double t, double targetDeg, double kPPerDeg, boolean readAmps) {
        if (!zeroed) {
            return drive(t, 0, readAmps);
        }
        return drive(t, TurretMath.seekPower(deg(), targetDeg, kPPerDeg), readAmps);
    }

    /** encoder travel since this object was made (deg) - the bench window when not zeroed */
    public double degFromInit() {
        return motor == null ? Double.NaN : (motor.getCurrentPosition() - initTicks) / TurretMath.TICKS_PER_DEG;
    }

    /**
     * Wiring / bench check (LR1 System Check): |power| <= 0.15 and the guard always on (encoder watchdog, current).
     * Zeroed: the normal soft limits ({@link #drive}). NOT zeroed: never more than +-20 deg of encoder travel from
     * where the turret was at INIT, and the caller must only allow it with an explicit operator chord (bench / turret
     * free of the harness) - the window is relative, so it can still cross a soft limit if the turret starts near one.
     */
    public double driveBench(double t, double wanted) {
        if (motor == null) {
            return 0;
        }
        double p = Math.max(-UNZEROED_POWER, Math.min(UNZEROED_POWER, wanted));
        if (zeroed) {
            return drive(t, p, true);
        }
        double rel = degFromInit();
        if ((rel >= UNZEROED_RANGE_DEG && p > 0) || (rel <= -UNZEROED_RANGE_DEG && p < 0)) {
            p = 0;
        }
        lastAmps = LR1Hardware.amps(motor);
        // the guard sees the window as if it were the middle of the range: only the encoder / current rules apply
        p = guard.update(t, p, motor.getCurrentPosition(), Double.NaN, TurretMath.MARK_DEG + rel);
        if (!Double.isNaN(lastAmps) && lastAmps > LR1Config.TURRET_LIMIT_AMPS) {
            p = 0;
        }
        LR1Hardware.power(motor, p);
        lastPower = p;
        return p;
    }

    public void stop() {
        if (skipZeroLoop()) {
            return;
        }
        LR1Hardware.power(motor, 0);
        lastPower = 0;
        if (zeroed && motor != null) {
            TurretZeroMemory.remember(motor.getCurrentPosition());   // turned by hand: the encoder still counts
        }
    }

    /**
     * End of an OpMode (review 2 #6): power 0 + BRAKE, then wait (at most maxS) until the encoder is still for two
     * reads and remember THAT reading - a turret that coasted after the last loop must not break the zero carry-over.
     *
     * @param refresh clears the bulk cache (LR1Hardware::refresh) so every read is fresh
     * @return true = an interrupt (STOP) was seen and cleared: the caller restores it when it is done. The wait is not
     *         cut short by it (no interruptible sleep: {@link StillWait#PARK}) and the flag is clear for the writes
     */
    public boolean settleAndRemember(Runnable refresh, double maxS) {
        boolean interrupted = Thread.interrupted();
        if (motor == null || !zeroed) {
            return interrupted;
        }
        try {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setPower(0);
            long end = System.nanoTime() + (long) (maxS * 1e9);
            double last = Double.NaN;
            int still = 0;
            while (System.nanoTime() < end && still < 2) {
                refresh.run();
                double ticks = motor.getCurrentPosition();
                still = !Double.isNaN(last) && Math.abs(ticks - last) <= 1 ? still + 1 : 0;
                last = ticks;
                TurretZeroMemory.remember(ticks);
                interrupted |= StillWait.PARK.pause(20_000_000L);
            }
        } catch (RuntimeException ignored) {
            // the last remembered reading stays
        }
        return interrupted | Thread.interrupted();
    }

    public TurretGuard guard() {
        return guard;
    }

    /**
     * Driver B (TurretFaultClear decided it may): clears ONLY a CURRENT fault while the zero is still trusted
     * (TurretZeroMemory valid); every other fault stays for the pit re-zero. True = cleared.
     */
    public boolean clearCurrentFault() {
        if (guard.fault() != TurretGuard.Fault.CURRENT || !zeroed || !TurretZeroMemory.valid()) {
            return false;
        }
        guard.reset();
        return true;
    }

    /** zeroed and the zero still trusted (no JUMP / LIMIT since, encoder where it was last seen) */
    public boolean zeroTrusted() {
        return zeroed && motor != null && TurretZeroMemory.valid();
    }

    public double lastPower() {
        return lastPower;
    }

    public double lastAmps() {
        return lastAmps;
    }

    public DcMotorEx motor() {
        return motor;
    }
}
