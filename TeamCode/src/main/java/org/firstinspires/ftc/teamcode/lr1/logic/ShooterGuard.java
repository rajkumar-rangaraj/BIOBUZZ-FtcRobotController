package org.firstinspires.ftc.teamcode.lr1.logic;

import java.util.Locale;

/**
 * Flywheel fault detection for every OpMode that spins the shooter (matches, component test, bench). Latched until
 * {@link #reset()}; the caller sends power 0.
 * <ul>
 *   <li>NO SPEED: |power| above {@link #powerAbove} for {@link #faultS} while the SIGNED measured speed stays under
 *       {@link #minFrac} of the target - belt off, encoder E-SHO unplugged, flywheel blocked, or turning BACKWARDS
 *       (motor leads / direction reversed: -2600 measured for a +2600 target is a fault, not "fast enough");</li>
 *   <li>CURRENT: above {@link #ampsLimit} for {@link #ampsS} (only when the current is read; NaN = not read).</li>
 * </ul>
 * Start-up tolerant: the speed rule ignores the first {@link #startupS}, the current rule the first
 * {@link #ampsStartupS} after a spin-up from 0 (a 6000 RPM motor starts near its ~9 A stall current). Pure Java.
 */
public class ShooterGuard {
    public double powerAbove = 0.5, minFrac = 0.10, faultS = 0.5, startupS = 0.5;
    public double ampsLimit = 8.0, ampsS = 1.0, ampsStartupS = 1.5;

    private boolean faulted = false;
    private double lowSince = Double.NaN, ampsSince = Double.NaN, spinUpT = Double.NaN;
    private String reason = "ok";

    public double update(double t, double power, double measured, double target) {
        return update(t, power, measured, target, Double.NaN);
    }

    /**
     * @param t          time (s)
     * @param power      power the controller wants to send
     * @param measured   measured speed, SIGNED (same unit as target; NaN = no encoder = 0)
     * @param target     target speed (<= 0 = off)
     * @param amps       motor current (NaN = not read this loop)
     * @return the power that may be sent (0 once faulted)
     */
    public double update(double t, double power, double measured, double target, double amps) {
        if (faulted) {
            return 0;
        }
        if (target <= 0) {
            spinUpT = Double.NaN;
            lowSince = Double.NaN;
            ampsSince = Double.NaN;
            return power;
        }
        if (Double.isNaN(spinUpT)) {
            spinUpT = t;
        }
        double m = Double.isNaN(measured) ? 0 : measured;
        boolean low = Math.abs(power) > powerAbove && m < minFrac * target && t - spinUpT >= startupS;
        lowSince = low ? (Double.isNaN(lowSince) ? t : lowSince) : Double.NaN;
        if (!Double.isNaN(lowSince) && t - lowSince >= faultS) {
            return fault(m < 0
                    ? String.format(Locale.US, "SHOOTER BACKWARDS: %.0f for a target of %.0f - motor direction / leads?",
                    m, target)
                    : String.format(Locale.US, "SHOOTER: power %.2f for %.1f s but only %.0f of %.0f - belt / "
                    + "encoder E-SHO / flywheel blocked?", power, faultS, m, target));
        }
        if (!Double.isNaN(amps)) {
            boolean high = amps > ampsLimit && t - spinUpT >= ampsStartupS;
            ampsSince = high ? (Double.isNaN(ampsSince) ? t : ampsSince) : Double.NaN;
            if (!Double.isNaN(ampsSince) && t - ampsSince >= ampsS) {
                return fault(String.format(Locale.US, "SHOOTER CURRENT: %.1f A > %.1f A for %.1f s - binding / "
                        + "rubbing flywheel?", amps, ampsLimit, ampsS));
            }
        }
        return power;
    }

    private double fault(String why) {
        faulted = true;
        reason = why;
        return 0;
    }

    public boolean faulted() {
        return faulted;
    }

    public String reason() {
        return reason;
    }

    public void reset() {
        faulted = false;
        lowSince = Double.NaN;
        ampsSince = Double.NaN;
        spinUpT = Double.NaN;
        reason = "ok";
    }
}
