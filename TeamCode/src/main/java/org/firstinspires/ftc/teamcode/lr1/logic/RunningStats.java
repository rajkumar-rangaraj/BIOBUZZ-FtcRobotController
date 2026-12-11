package org.firstinspires.ftc.teamcode.lr1.logic;

/** Mean and standard deviation without storing the samples (Welford). Pure Java. */
public class RunningStats {
    private long n = 0;
    private double mean = 0, m2 = 0, min = Double.NaN, max = Double.NaN;

    public void add(double x) {
        if (Double.isNaN(x)) {
            return;
        }
        n++;
        double d = x - mean;
        mean += d / n;
        m2 += d * (x - mean);
        min = n == 1 ? x : Math.min(min, x);
        max = n == 1 ? x : Math.max(max, x);
    }

    public long count() {
        return n;
    }

    public double mean() {
        return n == 0 ? Double.NaN : mean;
    }

    /** sample standard deviation (n - 1) */
    public double sd() {
        return n < 2 ? Double.NaN : Math.sqrt(m2 / (n - 1));
    }

    /** sd as a percentage of the mean */
    public double cvPercent() {
        return n < 2 || mean == 0 ? Double.NaN : 100.0 * sd() / Math.abs(mean);
    }

    public double min() {
        return min;
    }

    public double max() {
        return max;
    }

    public void reset() {
        n = 0;
        mean = 0;
        m2 = 0;
        min = Double.NaN;
        max = Double.NaN;
    }
}
