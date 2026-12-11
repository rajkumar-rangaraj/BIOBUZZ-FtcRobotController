package org.firstinspires.ftc.teamcode.lr1.logic;

import java.util.ArrayDeque;
import java.util.Iterator;

/**
 * G407 v12.1 count edge: "a ball entering the shaft-0 nip". Proposed detector (cad/g407_dynamic.py SENSOR):
 * mean current of the last WINDOW minus the mean of the WINDOW before it > THRESHOLD (A), AND the indexer encoder
 * speed dropped by more than VEL_DIP (fraction) between the same two windows. After an edge the detector waits
 * LOCKOUT s and until the condition has been false once (re-arm), so one ball gives one edge.
 *
 * Model numbers (ASSUMED until TEST_PLAN G407-S2 / S4): step 0.50 +- 0.12 A, read noise 0.08 A (0.15 A with battery
 * sag), 20 ms loop -> WINDOW 0.06 s = 3 reads, THRESHOLD 0.25 A. SAMPLE_PERIOD 0.02 makes the bench (fast loop)
 * see only one read per 20 ms like the robot; 0 = use every read. Pure Java (unit tested).
 */
public class CurrentStepDetector {
    public double thresholdA = 0.25;
    public double windowS = 0.06;
    public double velDipFrac = 0.03;
    public double lockoutS = 0.15;
    public boolean requireVelDip = true;
    public double samplePeriodS = 0.0;

    private static final class S {
        final double t, a, v;

        S(double t, double a, double v) {
            this.t = t;
            this.a = a;
            this.v = v;
        }
    }

    private final ArrayDeque<S> buf = new ArrayDeque<>();
    private double lastAccepted = Double.NEGATIVE_INFINITY;
    private double lastEdge = Double.NEGATIVE_INFINITY;
    private boolean armed = true;
    private int edges = 0;
    private double lastStep = Double.NaN, lastDip = Double.NaN, step = Double.NaN, dip = Double.NaN;
    private final RunningStats edgeSteps = new RunningStats();

    /**
     * @param t   time (s)
     * @param amps indexer current (A)
     * @param vel indexer encoder velocity (ticks/s, sign ignored)
     * @return true on a new count edge
     */
    public boolean update(double t, double amps, double vel) {
        if (samplePeriodS > 0 && t - lastAccepted < samplePeriodS - 1e-6) {
            return false;
        }
        lastAccepted = t;
        buf.addLast(new S(t, amps, Math.abs(vel)));
        while (!buf.isEmpty() && buf.peekFirst().t < t - 2 * windowS - 1e-9) {
            buf.removeFirst();
        }
        double sa1 = 0, sv1 = 0, sa0 = 0, sv0 = 0;
        int n1 = 0, n0 = 0;
        for (Iterator<S> it = buf.iterator(); it.hasNext(); ) {
            S s = it.next();
            if (s.t > t - windowS + 1e-9) {
                sa1 += s.a;
                sv1 += s.v;
                n1++;
            } else {
                sa0 += s.a;
                sv0 += s.v;
                n0++;
            }
        }
        if (n0 == 0 || n1 == 0) {
            step = Double.NaN;
            dip = Double.NaN;
            return false;
        }
        step = sa1 / n1 - sa0 / n0;
        double vBefore = sv0 / n0;
        dip = vBefore < 1 ? 0 : (vBefore - sv1 / n1) / vBefore;
        boolean cond = step > thresholdA && (!requireVelDip || dip > velDipFrac);
        if (!cond) {
            armed = true;
            return false;
        }
        if (!armed || t - lastEdge < lockoutS) {
            return false;
        }
        armed = false;
        lastEdge = t;
        edges++;
        lastStep = step;
        lastDip = dip;
        edgeSteps.add(step);
        return true;
    }

    public int edges() {
        return edges;
    }

    /** current step (A) of the last edge */
    public double lastStep() {
        return lastStep;
    }

    public double lastDip() {
        return lastDip;
    }

    /** live values of the last evaluated sample (for the log) */
    public double step() {
        return step;
    }

    public double dip() {
        return dip;
    }

    public RunningStats edgeSteps() {
        return edgeSteps;
    }

    public void reset() {
        buf.clear();
        lastAccepted = Double.NEGATIVE_INFINITY;
        lastEdge = Double.NEGATIVE_INFINITY;
        armed = true;
        edges = 0;
        lastStep = Double.NaN;
        lastDip = Double.NaN;
        edgeSteps.reset();
    }
}
