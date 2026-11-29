package org.firstinspires.ftc.teamcode.lr1.logic;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;

/**
 * Finds each shot in the flywheel speed and measures it (TEST_PLAN S-cal / S1 / S2):
 * a shot starts when the speed falls DIP_START below the target after the wheel was "armed" (within RECOVER of the
 * target for ARM_HOLD s); it ends when the speed is back within RECOVER (recovery time) or after TIMEOUT.
 * Per shot: the speed the ball met (encoder-count slope over PRE_WINDOW just before the dip - an exact average, not the
 * coarse 28-count velocity), the lowest speed, dip %, recovery s and the energy the wheel lost
 * dE/E = 1 - (min/pre)^2. Ball exit speed ~ sqrt(dE), so its scatter is about HALF the dE scatter: that "exit-speed
 * proxy" is a hint, the phone video (S-cal) is the real number. Pure Java (unit tested).
 */
public class ShotAnalyzer {
    public double dipStartFrac = 0.03;
    public double recoverFrac = 0.01;
    public double armHoldS = 0.15;
    public double preWindowS = 0.10;
    public double preGapS = 0.02;
    public double timeoutS = 1.5;

    public static class Shot {
        public int index;
        public double t, preSpeed, minSpeed, dipPct, recoveryS, energyFrac, target;
    }

    private final ArrayDeque<double[]> hist = new ArrayDeque<>();   // {t, ticks}
    private final List<Shot> shots = new ArrayList<>();
    private final RunningStats pre = new RunningStats(), dip = new RunningStats(), rec = new RunningStats(),
            energy = new RunningStats();
    private double armSince = Double.NaN;
    private Shot cur = null;
    private Shot finished = null;

    /** @return the shot that just FINISHED this call (else null) */
    public Shot update(double t, double ticks, double speed, double target) {
        finished = null;
        hist.addLast(new double[]{t, ticks});
        while (hist.size() > 2 && hist.peekFirst()[0] < t - (preWindowS + preGapS + 0.3)) {
            hist.removeFirst();
        }
        if (target <= 0) {
            cur = null;
            armSince = Double.NaN;
            return null;
        }
        if (cur == null) {
            boolean near = Math.abs(speed - target) <= recoverFrac * target;
            if (near) {
                if (Double.isNaN(armSince)) {
                    armSince = t;
                }
            } else if (speed > target * (1 - dipStartFrac)) {
                armSince = Double.NaN;
            }
            boolean armed = !Double.isNaN(armSince) && t - armSince >= armHoldS;
            if (armed && speed < target * (1 - dipStartFrac)) {
                cur = new Shot();
                cur.t = t;
                cur.target = target;
                cur.minSpeed = speed;
                cur.preSpeed = slope(t - preGapS - preWindowS, t - preGapS);
                armSince = Double.NaN;
            }
            return null;
        }
        cur.minSpeed = Math.min(cur.minSpeed, speed);
        boolean back = speed >= target * (1 - recoverFrac);
        if (back || t - cur.t > timeoutS) {
            cur.recoveryS = back ? t - cur.t : Double.NaN;
            double p = Double.isNaN(cur.preSpeed) ? target : cur.preSpeed;
            cur.dipPct = 100.0 * (p - cur.minSpeed) / p;
            cur.energyFrac = 1.0 - (cur.minSpeed / p) * (cur.minSpeed / p);
            cur.index = shots.size() + 1;
            shots.add(cur);
            pre.add(cur.preSpeed);
            dip.add(cur.dipPct);
            rec.add(cur.recoveryS);
            energy.add(cur.energyFrac);
            finished = cur;
            cur = null;
            armSince = back ? t : Double.NaN;
        }
        return finished;
    }

    /** average speed (ticks/s) from the encoder counts between t0 and t1 (nearest logged samples) */
    private double slope(double t0, double t1) {
        double[] a = null, b = null;
        for (double[] h : hist) {
            if (a == null && h[0] >= t0 - 1e-9) {
                a = h;
            }
            if (h[0] <= t1 + 1e-9) {
                b = h;
            }
        }
        if (a == null || b == null || b[0] - a[0] < 0.5 * (t1 - t0)) {
            return Double.NaN;
        }
        return (b[1] - a[1]) / (b[0] - a[0]);
    }

    public boolean inShot() {
        return cur != null;
    }

    public List<Shot> shots() {
        return shots;
    }

    public RunningStats preSpeedStats() {
        return pre;
    }

    public RunningStats dipStats() {
        return dip;
    }

    public RunningStats recoveryStats() {
        return rec;
    }

    public RunningStats energyStats() {
        return energy;
    }

    /** exit-speed scatter estimate (%): half the scatter of the energy the wheel gave each ball */
    public double exitSpeedProxySigmaPct() {
        return 0.5 * energy.cvPercent();
    }

    public void reset() {
        hist.clear();
        shots.clear();
        pre.reset();
        dip.reset();
        rec.reset();
        energy.reset();
        armSince = Double.NaN;
        cur = null;
    }
}
