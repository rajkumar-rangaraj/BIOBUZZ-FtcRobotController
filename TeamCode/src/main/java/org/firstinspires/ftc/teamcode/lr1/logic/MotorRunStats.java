package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * Collects what a timed motor run needs for {@link CheckEvaluators#motorRun}: encoder change, mean velocity after
 * the spin-up time, peak current. Pure Java.
 */
public class MotorRunStats {
    private final double spinUpS;
    private double t0 = Double.NaN, ticks0 = 0, lastTicks = 0;
    private double velSum = 0, peakAmps = Double.NaN;
    private int velN = 0;

    public MotorRunStats(double spinUpS) {
        this.spinUpS = spinUpS;
    }

    public void start(double t, double ticks) {
        t0 = t;
        ticks0 = ticks;
        lastTicks = ticks;
        velSum = 0;
        velN = 0;
        peakAmps = Double.NaN;
    }

    public void sample(double t, double ticks, double vel, double amps) {
        if (Double.isNaN(t0)) {
            start(t, ticks);
        }
        lastTicks = ticks;
        if (t - t0 >= spinUpS && !Double.isNaN(vel)) {
            velSum += vel;
            velN++;
        }
        if (!Double.isNaN(amps)) {
            peakAmps = Double.isNaN(peakAmps) ? amps : Math.max(peakAmps, amps);
        }
    }

    public double elapsed(double t) {
        return Double.isNaN(t0) ? 0 : t - t0;
    }

    public double deltaTicks() {
        return lastTicks - ticks0;
    }

    public double avgVel() {
        return velN == 0 ? 0 : velSum / velN;
    }

    public double peakAmps() {
        return peakAmps;
    }
}
