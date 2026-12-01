package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * Software flywheel velocity controller (run every loop, output = motor power): battery-compensated feedforward
 * kS + kV * target, plus P and I on the speed error with conditional-integration anti-windup (the integral only
 * grows when the output is not saturated, or when the error would pull it back) - the controller sim/shot_dynamics.py
 * found necessary (v10: no anti-windup overshoots 4.6 % and settles after 4.9 s).
 * Units: ticks/s in, power (-1..1) out; kV and kS are at NOMINAL_V and scaled by NOMINAL_V / battery volts.
 * Pure Java (unit tested).
 */
public class FlywheelController {
    public static final double NOMINAL_V = 12.0;

    public double kV = 1.0 / 2800.0;   // power per tick/s at 12 V (6000 RPM motor: ~2800 ticks/s free at 12 V)
    public double kS = 0.02;           // static friction power
    public double kP = 0.006;          // power per tick/s of error (sim 1 Dec: 0.002 -> 0.006; CONFIRM with the
                                       // LR1BenchShooter step test: overshoot, settle time, no oscillation)
    public double kI = 0.006;          // power per (tick/s * s) (sim 1 Dec: 0.002 -> 0.006; CONFIRM as kP)
    public double iMax = 0.25;         // |integral| limit (power)

    private double integ = 0, lastOut = 0;

    public double update(double dt, double target, double measured, double volts) {
        if (target <= 0) {
            integ = 0;
            lastOut = 0;
            return 0;
        }
        double comp = Double.isNaN(volts) || volts < 6 ? 1.0 : NOMINAL_V / volts;
        double ff = (kS + kV * target) * comp;
        double e = target - measured;
        double unsat = ff + kP * e + integ;
        boolean saturatedHigh = unsat >= 1.0 && e > 0;
        boolean saturatedLow = unsat <= 0.0 && e < 0;
        if (!saturatedHigh && !saturatedLow && dt > 0 && dt < 0.5) {
            integ += kI * e * dt;
            integ = Math.max(-iMax, Math.min(iMax, integ));
        }
        lastOut = Math.max(0.0, Math.min(1.0, ff + kP * e + integ));
        return lastOut;
    }

    public double integral() {
        return integ;
    }

    public double lastOutput() {
        return lastOut;
    }

    public void reset() {
        integ = 0;
        lastOut = 0;
    }
}
