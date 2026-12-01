package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * Ball OUT = a credible flywheel speed dip (sim recommendation, review 1 Dec): the measured RPM is more than
 * {@link #dropFrac} (3 %) below the HIGHEST finite reading of the last {@link #windowS} (0.1 s), while the kicker runs
 * or ran within {@link #kickWindowS} (the feed stops as soon as the speed leaves the 1.5 % ready band, i.e. BEFORE the
 * 3 % mark is crossed). One dip per ball: after a dip it re-arms only once the speed is back above
 * {@link #rearmFrac} of the reference. A NaN / infinite reading is never a dip and is not stored (a dropped sample
 * must not count a shot). Pure Java.
 */
public class DipDetector {
    public double dropFrac = 0.03;
    public double windowS = 0.10;
    /** re-arm level: BELOW the ready band (1.5 % + one count), so a ball fed at the edge of "ready" is still seen */
    public double rearmFrac = 0.98;
    public double kickWindowS = 0.20;

    private static final int N = 32;
    private final double[] ts = new double[N], vs = new double[N];
    private int n = 0, head = 0;
    private boolean armed = true;
    private double refAtDip = Double.NaN, lastKickT = Double.NEGATIVE_INFINITY;

    /**
     * @param kicking  the kicker ran this loop (a dip without a recent kick is not a ball)
     * @return true once per credible dip
     */
    public boolean update(double t, double rpm, boolean kicking) {
        if (kicking) {
            lastKickT = t;
        }
        if (!Double.isFinite(rpm) || !Double.isFinite(t)) {
            return false;
        }
        double ref = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < n; i++) {
            int k = (head - 1 - i + N) % N;
            if (ts[k] < t - windowS - 1e-9) {
                break;
            }
            ref = Math.max(ref, vs[k]);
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
        if (t - lastKickT <= kickWindowS && ref > 0 && rpm < (1 - dropFrac) * ref) {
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
    }
}
