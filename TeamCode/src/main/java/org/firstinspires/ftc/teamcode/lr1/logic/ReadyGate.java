package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * shooterReady: the measured speed within +-TOL of the target for HOLD s in a row (SHOT_SIM: 1 % for 0.20 s;
 * SOFTWARE_PLAN: 1.5 % for 60 ms). Pure Java.
 */
public class ReadyGate {
    public double tolFrac = 0.01;
    public double holdS = 0.20;

    private double inSince = Double.NaN;

    public boolean update(double t, double measured, double target) {
        if (target <= 0 || Math.abs(measured - target) > tolFrac * target) {
            inSince = Double.NaN;
            return false;
        }
        if (Double.isNaN(inSince)) {
            inSince = t;
        }
        return t - inSince >= holdS;
    }

    public void reset() {
        inSince = Double.NaN;
    }
}
