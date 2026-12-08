package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * v17 blocker item 5 at the MOTOR-WRITE layer (review: the cap must judge the reading taken in the same write, not a
 * loop-old one): a forward command is cut to 0 for {@link #restS} once a current read under FORWARD power is at or above
 * {@link #capA}. {@link #capA} NaN = off (pass-through: the v12.1 behaviour). Pure Java (unit tested).
 */
public class ForwardCap {
    /** the cap (A); NaN = no cap */
    public double capA = Double.NaN;
    public double restS = 0.3;
    private double capT = Double.NaN;

    /**
     * @param t         time (s)
     * @param cmd       the power about to be written
     * @param amps      the current read right before this write (NaN = not read)
     * @param ampsPower the power that was applied while {@code amps} was read
     * @return the power to write
     */
    public double apply(double t, double cmd, double amps, double ampsPower) {
        if (!Double.isFinite(capA)) {
            return cmd;
        }
        if (ampsPower > 0 && Double.isFinite(amps) && amps >= capA) {
            capT = t;
        }
        return cmd > 0 && Double.isFinite(capT) && t - capT < restS ? 0 : cmd;
    }

    /** cut now (resting after a cap) */
    public boolean resting(double t) {
        return Double.isFinite(capA) && Double.isFinite(capT) && t - capT < restS;
    }
}
