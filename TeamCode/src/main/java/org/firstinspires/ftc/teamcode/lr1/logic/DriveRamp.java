package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * 5 Dec: the robot turned 5-8 deg in the first 0.5 s of every start (gyro), then drove straight: the right wheels
 * need ~2x the current to accelerate and fall behind. This limits how fast the drive can SPEED UP (full power after
 * 1 / {@link #ratePerS} s) so no wheel is torque-limited; slowing down / stopping is never delayed. All 4 wheel powers
 * are scaled by the same factor, so the direction of travel is unchanged. Pure Java (DriveRampTest).
 */
public class DriveRamp {
    public double ratePerS = 1.5;   // 5 Dec: 3.0 left a 3-5 deg twitch (2/3 of it wheel slip) - gentler start
    private double mag = 0, lastT = Double.NaN;

    /** @param p wheel powers (any order); returns a new array */
    public double[] apply(double t, double[] p) {
        double target = 0;
        for (double v : p) {
            target = Math.max(target, Math.abs(v));
        }
        double dt = Double.isNaN(lastT) ? 0 : Math.max(0, Math.min(0.1, t - lastT));
        lastT = t;
        mag = Math.min(target, mag + ratePerS * dt);
        double s = target > 1e-9 ? mag / target : 1;
        double[] out = new double[p.length];
        for (int i = 0; i < p.length; i++) {
            out[i] = p[i] * s;
        }
        return out;
    }

    public void reset() {
        mag = 0;
        lastT = Double.NaN;
    }
}
