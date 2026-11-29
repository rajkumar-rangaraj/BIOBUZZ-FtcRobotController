package org.firstinspires.ftc.teamcode.lr1.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretGuard;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;

/**
 * The turret motor behind the v13 software limits. Every power goes through {@link TurretMath#limitPower} and the
 * {@link TurretGuard}; nothing moves until the encoder has been zeroed on the alignment mark ({@link #zeroOnMark()},
 * turret turned there by hand, = 180 deg = straight back).
 */
public class Turret {
    private final DcMotorEx motor;
    private final TurretGuard guard = new TurretGuard();
    private boolean zeroed = false;
    private double lastPower = 0, lastAmps = Double.NaN;

    public Turret(DcMotorEx motor) {
        this.motor = motor;
    }

    public boolean present() {
        return motor != null;
    }

    /** the turret is ON the alignment mark right now (turned there by hand, motor at 0) */
    public void zeroOnMark() {
        if (motor == null) {
            return;
        }
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        guard.reset();
        zeroed = true;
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
        double deg = deg();
        lastAmps = readAmps ? LR1Hardware.amps(motor) : Double.NaN;
        double p = TurretMath.limitPower(deg, wanted, velDegS());
        p = guard.update(t, p, motor.getCurrentPosition(), lastAmps, deg);
        LR1Hardware.power(motor, p);
        lastPower = p;
        return p;
    }

    /** P seek toward a target angle (legalised to the soft limits), same safety as {@link #drive} */
    public double seek(double t, double targetDeg, double kPPerDeg, boolean readAmps) {
        if (!zeroed) {
            return drive(t, 0, readAmps);
        }
        return drive(t, TurretMath.seekPower(deg(), targetDeg, kPPerDeg), readAmps);
    }

    public void stop() {
        LR1Hardware.power(motor, 0);
        lastPower = 0;
    }

    public TurretGuard guard() {
        return guard;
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
