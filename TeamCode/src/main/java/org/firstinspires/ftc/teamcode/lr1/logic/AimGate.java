package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * Turret aim converged: |legal target - measured angle| within {@link #tolDeg} for {@link #holdS} in a row. AUTO
 * feeds only when the flywheel is ready AND this is true (a loss during the volley gets the same grace as a
 * flywheel dip in BlockerSequence). Pure Java.
 */
public class AimGate {
    /** > the seek deadband (TURRET_DEADBAND_DEG 1.5) so a settled turret always counts as aimed */
    public double tolDeg = 2.0;
    public double holdS = 0.20;

    private double inSince = Double.NaN;

    public boolean update(double t, double deg, double targetDeg) {
        if (Double.isNaN(deg) || Double.isNaN(targetDeg) || Math.abs(targetDeg - deg) > tolDeg) {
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
