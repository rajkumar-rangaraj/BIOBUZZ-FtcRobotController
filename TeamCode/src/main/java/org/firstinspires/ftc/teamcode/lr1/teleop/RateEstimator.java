package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.logic.PoseMath;

/**
 * Low-pass filtered derivative of a sampled value (or of an angle, unwrapped). Pure Java. NaN samples and
 * non-increasing / huge time steps restart it (rate 0) instead of producing a NaN or a spike.
 */
public class RateEstimator {
    /** filter time constant (s): 0 = raw finite difference */
    public double tauS;
    private final boolean angle;
    private double lastT = Double.NaN, lastV = Double.NaN, rate = 0;

    public RateEstimator(double tauS, boolean angle) {
        this.tauS = tauS;
        this.angle = angle;
    }

    public double update(double t, double v) {
        if (!Double.isFinite(v) || !Double.isFinite(t)) {
            reset();
            return 0;
        }
        double dt = t - lastT;
        if (Double.isNaN(lastT) || !(dt > 1e-4) || dt > 0.5) {
            lastT = t;
            lastV = v;
            rate = 0;
            return rate;
        }
        double dv = angle ? PoseMath.wrapPi(v - lastV) : v - lastV;
        double raw = dv / dt;
        double a = tauS <= 0 ? 1.0 : dt / (tauS + dt);
        rate += a * (raw - rate);
        lastT = t;
        lastV = v;
        return rate;
    }

    public double rate() {
        return rate;
    }

    /** forget the history (after a pose reset the jump is not a motion) */
    public void reset() {
        lastT = Double.NaN;
        lastV = Double.NaN;
        rate = 0;
    }
}
