package org.firstinspires.ftc.teamcode.lr1.logic;

import java.util.ArrayDeque;

/**
 * Read noise of a signal (TEST_PLAN G407-S4 "noise <= 0.10 A"): the spread of each read around the mean of the
 * last WINDOW s, collected only while the caller says the signal is QUIET (no ball near the nip). Pure Java.
 */
public class NoiseMeter {
    public double windowS = 0.3;

    private final ArrayDeque<double[]> buf = new ArrayDeque<>();
    private double sum = 0;
    private final RunningStats resid = new RunningStats();

    public void update(double t, double x, boolean quiet) {
        if (Double.isNaN(x)) {
            return;
        }
        buf.addLast(new double[]{t, x});
        sum += x;
        while (buf.peekFirst()[0] < t - windowS) {
            sum -= buf.removeFirst()[1];
        }
        if (quiet && buf.size() >= 5) {
            resid.add(x - sum / buf.size());
        }
    }

    /** standard deviation of the quiet reads (same units as x) */
    public double sd() {
        return resid.sd();
    }

    public long samples() {
        return resid.count();
    }

    public void reset() {
        buf.clear();
        sum = 0;
        resid.reset();
    }
}
