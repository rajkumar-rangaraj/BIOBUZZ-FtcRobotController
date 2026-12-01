package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * A deliberate hold: true ONCE when the button has been held for {@link #holdS} without a break while the condition
 * allowed it the whole time. A button already held when this object first sees it (e.g. still held from INIT into
 * START, or from the previous OpMode) must be released first. After firing it needs a release. Pure Java.
 */
public class HoldToConfirm {
    public double holdS;
    private double since = Double.NaN;
    private boolean first = true, needRelease = false;

    public HoldToConfirm(double holdS) {
        this.holdS = holdS;
    }

    /**
     * @param held     the button (or chord) is held now
     * @param allowed  the action is allowed now (e.g. turret still); a "no" restarts the hold
     */
    public boolean update(double t, boolean held, boolean allowed) {
        if (first) {
            first = false;
            needRelease = held;
        }
        if (!held) {
            needRelease = false;
            since = Double.NaN;
            return false;
        }
        if (needRelease || !allowed) {
            since = Double.NaN;
            return false;
        }
        if (Double.isNaN(since)) {
            since = t;
        }
        if (t - since >= holdS) {
            needRelease = true;
            since = Double.NaN;
            return true;
        }
        return false;
    }

    /** 0..1 progress of the current hold (for the screen) */
    public double progress(double t) {
        return Double.isNaN(since) || holdS <= 0 ? 0 : Math.min(1, (t - since) / holdS);
    }
}
