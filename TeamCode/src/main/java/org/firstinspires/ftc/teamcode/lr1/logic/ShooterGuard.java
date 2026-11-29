package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * Flywheel fault detection for every OpMode that spins the shooter (matches, component test, bench): power above
 * {@link #powerAbove} for {@link #faultS} while the measured speed stays under {@link #minFrac} of the target = belt
 * off / encoder E-SHO unplugged / flywheel blocked -> power 0, latched until {@link #reset()}. The first
 * {@link #startupS} after a spin-up from 0 are ignored (the flywheel needs a moment to start turning). Pure Java.
 */
public class ShooterGuard {
    public double powerAbove = 0.5, minFrac = 0.10, faultS = 0.5, startupS = 0.5;

    private boolean faulted = false;
    private double lowSince = Double.NaN, spinUpT = Double.NaN;
    private String reason = "ok";

    /**
     * @param t          time (s)
     * @param power      power the controller wants to send
     * @param measured   measured speed (any unit, same as target; NaN = no encoder = 0)
     * @param target     target speed (<= 0 = off)
     * @return the power that may be sent (0 once faulted)
     */
    public double update(double t, double power, double measured, double target) {
        if (faulted) {
            return 0;
        }
        if (target <= 0) {
            spinUpT = Double.NaN;
            lowSince = Double.NaN;
            return power;
        }
        if (Double.isNaN(spinUpT)) {
            spinUpT = t;
        }
        double m = Double.isNaN(measured) ? 0 : Math.abs(measured);
        boolean low = Math.abs(power) > powerAbove && m < minFrac * target && t - spinUpT >= startupS;
        if (!low) {
            lowSince = Double.NaN;
            return power;
        }
        if (Double.isNaN(lowSince)) {
            lowSince = t;
        }
        if (t - lowSince >= faultS) {
            faulted = true;
            reason = String.format(java.util.Locale.US,
                    "SHOOTER: power %.2f for %.1f s but only %.0f of %.0f - belt / encoder E-SHO / flywheel blocked?",
                    power, faultS, m, target);
            return 0;
        }
        return power;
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
        spinUpT = Double.NaN;
        reason = "ok";
    }
}
