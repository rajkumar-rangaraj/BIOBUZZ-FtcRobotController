package org.firstinspires.ftc.teamcode.lr1.logic;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

/**
 * Ball OUT = a credible flywheel speed dip (sim recommendation, reviews 1 + 2 Dec): the measured RPM is more than
 * {@link #dropFrac} (3 %) below the MEAN of the finite readings of the last {@link #windowS} (0.1 s; the mean, not the max:
 * one encoder count of jitter is +-43 RPM = 1.6 %), while the kicker runs
 * or ran within {@link #kickWindowS} (the feed stops as soon as the speed leaves the ready band, i.e. possibly BEFORE
 * the 3 % mark is crossed). Pure Java.
 * <ul>
 *   <li>the reference must be SETTLED: every reading of the window inside the ready band of the CURRENT target
 *       (LR1Config.SHOOTER_READY_TOL + _ABS_RPM) - a speed still coming down after a retarget is never a dip;</li>
 *   <li>a target change by more than that band clears the history (review 2: 2700 -> 2600 right after a kick was
 *       counted as a ball);</li>
 *   <li>one dip per ball: after a dip it re-arms when the speed is back above {@link #rearmFrac} of the reference OR
 *       when a new kick starts (the feed only resumes once the flywheel is ready again = the next ball);</li>
 *   <li>a NaN / infinite reading is never a dip and is not stored.</li>
 * </ul>
 */
public class DipDetector {
    public double dropFrac = 0.03;
    public double windowS = 0.10;
    public double rearmFrac = 0.98;
    public double kickWindowS = 0.20;
    public double bandFrac = LR1Config.SHOOTER_READY_TOL, bandAbs = LR1Config.SHOOTER_READY_TOL_ABS_RPM;

    private static final int N = 32;
    private final double[] ts = new double[N], vs = new double[N];
    private int n = 0, head = 0;
    private boolean armed = true, lastKicking = false;
    private double refAtDip = Double.NaN, lastKickT = Double.NEGATIVE_INFINITY, lastTarget = Double.NaN;

    /** without a target (no settled-reference rule) - kept for callers that do not know it */
    public boolean update(double t, double rpm, boolean kicking) {
        return update(t, rpm, kicking, Double.NaN);
    }

    /**
     * @param kicking    the kicker ran this loop (a dip without a recent kick is not a ball)
     * @param targetRpm  the flywheel target now (NaN = unknown: no settled check)
     * @return true once per credible dip
     */
    public boolean update(double t, double rpm, boolean kicking, double targetRpm) {
        if (kicking) {
            if (!lastKicking) {
                armed = true;                               // a new kick = the next ball
            }
            lastKickT = t;
        }
        lastKicking = kicking;
        boolean haveTarget = Double.isFinite(targetRpm) && targetRpm > 0;
        if (haveTarget && Double.isFinite(lastTarget)
                && Math.abs(targetRpm - lastTarget) > bandFrac * targetRpm + bandAbs) {
            n = 0;                                          // retarget: the old readings are no reference
            head = 0;
        }
        if (haveTarget) {
            lastTarget = targetRpm;
        }
        if (!Double.isFinite(rpm) || !Double.isFinite(t)) {
            return false;
        }
        double sum = 0, oldest = Double.NaN;
        int m = 0;
        boolean settled = true;
        for (int i = 0; i < n; i++) {
            int k = (head - 1 - i + N) % N;
            if (ts[k] < t - windowS - 1e-9) {
                break;
            }
            sum += vs[k];
            m++;
            oldest = ts[k];
            if (haveTarget && !ReadyGate.inBand(vs[k], targetRpm, bandFrac, bandAbs)) {
                settled = false;
            }
        }
        // the MEAN of the window (one encoder count of jitter, +-43 RPM, must not look like a 3 % dip); with a target
        // the window must also be full (>= 80 % of windowS of readings since the last retarget)
        double ref = m > 0 ? sum / m : Double.NEGATIVE_INFINITY;
        if (m == 0 || (haveTarget && t - oldest < 0.8 * windowS)) {
            settled = false;
        }
        ts[head] = t;
        vs[head] = rpm;
        head = (head + 1) % N;
        n = Math.min(N, n + 1);
        if (!armed) {
            if (rpm >= rearmFrac * refAtDip) {
                armed = true;
            }
            return false;
        }
        if (settled && t - lastKickT <= kickWindowS && ref > 0 && rpm < (1 - dropFrac) * ref) {
            armed = false;
            refAtDip = ref;
            return true;
        }
        return false;
    }

    public void reset() {
        n = 0;
        head = 0;
        armed = true;
        refAtDip = Double.NaN;
        lastTarget = Double.NaN;
    }
}
