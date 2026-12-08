package org.firstinspires.ftc.teamcode.lr1.logic;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

/**
 * Ball OUT = a credible flywheel speed dip (reviews 1-3 Dec). Pure Java, independent of the loop cadence.
 * <ul>
 *   <li><b>Baseline</b> = the MEAN of the finite readings from 0.05 s ({@link #guardS}: a ball's fall time, left out)
 *       to 0.15 s ago ({@link #windowS} 0.1 s) PLUS the one reading that crosses the far boundary - defined by time
 *       span, not sample count, so 10 / 20 / 35 / 50 ms loops all get a baseline; no boundary reading yet = no dip;</li>
 *   <li>with a target, the baseline must be SETTLED: every reading of it inside the ready band; ANY retarget by more
 *       than {@link #retargetFrac} (0.5 %) clears the history (2680 -> 2600 is not a ball);</li>
 *   <li><b>depth</b>: at least max({@link #dropFrac} 3 %, {@link #dropCounts} 2.5 encoder counts = 107 RPM) below the
 *       baseline - one count of jitter either way (+-43 RPM) can never reach it;</li>
 *   <li><b>persistence</b>: the NEXT valid reading, at most {@link #maxConfirmGapS} later and with no invalid reading
 *       in between, must still be at least max(1.5 %, 1.5 counts) below the same baseline (a single bad sample is no
 *       ball); the dip is reported on that second reading;</li>
 *   <li>the first low reading must come while the kicker runs or within {@link #kickWindowS} after it stopped;</li>
 *   <li>one dip per ball: re-armed when the speed is back above {@link #rearmFrac} of the baseline or a new kick starts;</li>
 *   <li>NaN / infinite readings are never stored and never a dip.</li>
 * </ul>
 * VERIFY on the robot (S-cal 50 Hz log): real ball dips at 2600 RPM must be deeper than 107 RPM (4.1 %); the model
 * says 6.6 % (SOFTWARE_PLAN), the sim 4-6 %.
 */
public class DipDetector {
    public double dropFrac = 0.03, dropCounts = 2.5;
    public double holdFrac = 0.015, holdCounts = 1.5;
    public double windowS = 0.10;
    /** the newest readings left out of the baseline (a ball's speed falls in ~40 ms) */
    public double guardS = 0.05;
    public double rearmFrac = 0.98;
    public double kickWindowS = 0.20;
    public double retargetFrac = 0.005;
    public double bandFrac = LR1Config.SHOOTER_READY_TOL, bandAbs = LR1Config.SHOOTER_READY_TOL_ABS_RPM;
    /** one encoder count of the hub velocity (RPM) */
    public double countRpm = LR1Config.SHOOTER_READY_TOL_ABS_RPM;

    private static final int N = 64;
    private final double[] ts = new double[N], vs = new double[N];
    private int n = 0, head = 0;
    private boolean armed = true, lastKicking = false;
    private double refAtDip = Double.NaN, lastKickT = Double.NEGATIVE_INFINITY, lastTarget = Double.NaN;
    private double candidateBase = Double.NaN, candidateT = Double.NaN;
    private boolean baselineValid = false;
    /** the confirming reading must follow the first low one within this (s); 50 ms loops + jitter */
    public double maxConfirmGapS = 0.065;

    /** without a target (no settled / retarget rules) */
    public boolean update(double t, double rpm, boolean kicking) {
        return update(t, rpm, kicking, Double.NaN);
    }

    /**
     * @param kicking    the kicker ran this loop
     * @param targetRpm  the flywheel target now (NaN = unknown)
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
        if (haveTarget && Double.isFinite(lastTarget) && Math.abs(targetRpm - lastTarget) > retargetFrac * targetRpm) {
            clearHistory();                                 // any real retarget: the old readings are no baseline
        }
        if (haveTarget) {
            lastTarget = targetRpm;
        }
        if (!Double.isFinite(rpm) || !Double.isFinite(t)) {
            candidateBase = Double.NaN;                     // an invalid reading breaks a pending confirmation
            baselineValid = false;
            return false;
        }
        if (!Double.isNaN(candidateBase) && !(t - candidateT <= maxConfirmGapS)) {
            candidateBase = Double.NaN;                     // the confirming reading came too late: stale
        }
        double base = baseline(t, haveTarget ? targetRpm : Double.NaN);
        baselineValid = !Double.isNaN(base);
        boolean dip = false;
        if (!Double.isNaN(candidateBase)) {
            // second reading: still clearly low against the SAME baseline -> a ball
            double hold = Math.max(holdFrac * candidateBase, holdCounts * countRpm);
            if (rpm <= candidateBase - hold) {
                dip = true;
                armed = false;
                refAtDip = candidateBase;
            }
            candidateBase = Double.NaN;
        } else if (armed && !Double.isNaN(base) && t - lastKickT <= kickWindowS) {
            double drop = Math.max(dropFrac * base, dropCounts * countRpm);
            if (rpm < base - drop) {
                candidateBase = base;                       // first low reading: wait for the next one
                candidateT = t;
            }
        }
        if (!armed && !dip && rpm >= rearmFrac * refAtDip) {
            armed = true;
        }
        if (Double.isNaN(candidateBase) || dip) {
            store(t, rpm);                                  // a pending low reading does not pull the baseline down
        }
        return dip;
    }

    /**
     * mean of the readings from guardS to guardS + windowS ago + the reading that crosses that far boundary; the newest
     * guardS (the 40 ms fall of a ball) is left out so a fine loop cadence never mixes the dip into its own baseline.
     * NaN = no complete or no settled baseline.
     */
    private double baseline(double t, double target) {
        double sum = 0;
        int m = 0;
        boolean boundary = false;
        double newest = t - guardS - 1e-9, oldest = t - guardS - windowS + 1e-9;
        for (int i = 0; i < n; i++) {
            int k = (head - 1 - i + N) % N;
            if (ts[k] > newest) {
                continue;                                   // too recent: may already be part of the dip
            }
            if (Double.isFinite(target) && !ReadyGate.inBand(vs[k], target, bandFrac, bandAbs)) {
                return Double.NaN;                          // not settled on this target
            }
            sum += vs[k];
            m++;
            if (ts[k] <= oldest) {
                // the reading that crosses the window boundary - but not one from long ago (a gap in the samples)
                boundary = ts[k] >= oldest - maxConfirmGapS;
                break;
            }
        }
        return boundary && m > 0 ? sum / m : Double.NaN;
    }

    /**
     * The last update had a complete, settled baseline (review 4 #6): a ball fed NOW can be seen. The feed waits for
     * this as well as for ReadyGate (60 ms in band): together the whole last 0.15 s is in the band, so a ball right
     * after a restart or after a recovery overshoot is never missed.
     */
    public boolean baselineValid() {
        return baselineValid;
    }

    /** false right after a dip until the speed is back above {@link #rearmFrac} of its baseline (or a new kick) */
    public boolean armed() {
        return armed;
    }

    private void store(double t, double rpm) {
        ts[head] = t;
        vs[head] = rpm;
        head = (head + 1) % N;
        n = Math.min(N, n + 1);
    }

    private void clearHistory() {
        n = 0;
        head = 0;
        candidateBase = Double.NaN;
        baselineValid = false;
    }

    public void reset() {
        clearHistory();
        armed = true;
        refAtDip = Double.NaN;
        lastTarget = Double.NaN;
    }
}
