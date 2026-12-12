package org.firstinspires.ftc.teamcode.biobuzz.pp;

/**
 * Trusted pose vs a fresh camera range of a CELL confirmed UP, both at the FRAME's time: the camera range is used once
 * they are more than {@code enterIn} apart (an untracked push TagFix still rejects), and the pose again only after
 * {@code exitFrames} new camera frames in a row within {@code exitIn} (no flipping around the edge). The caller skips
 * the check (camUsable false) while the robot moves fast. A missed camera frame keeps the last camera range for up to
 * {@code keepSec}; after that the range is DISPUTED (no ball goes on the disputed pose) until a fresh camera range or
 * the agreeing frames, but at most {@code holdMaxSec}: then the pose is used again ({@link #expired}).
 * No FTC SDK dependency: unit-tested (ShotSolverTest).
 */
public class RangeDisagree {
    private final double enterIn, exitIn, keepSec, holdMaxSec;
    private final int exitFrames;
    private boolean on = false;
    private boolean expired = false;
    private boolean unverified = false;
    private int verify = 0;
    private int agree = 0;
    private double camRange = Double.NaN, camT = Double.NaN;

    public RangeDisagree(double enterIn, double exitIn, int exitFrames, double keepSec, double holdMaxSec) {
        this.enterIn = enterIn;
        this.exitIn = exitIn;
        this.exitFrames = exitFrames;
        this.keepSec = keepSec;
        this.holdMaxSec = holdMaxSec;
    }

    public static RangeDisagree standard() {
        return new RangeDisagree(PpConstants.RANGE_DISAGREE_IN, PpConstants.RANGE_AGREE_IN,
                PpConstants.RANGE_AGREE_FRAMES, PpConstants.RANGE_KEEP_SEC, PpConstants.RANGE_HOLD_MAX_S);
    }

    /**
     * @param t              seconds
     * @param poseTrusted    POSE mode
     * @param poseAtFrameIn  the pose distance where the pose was when the camera frame was taken
     * @param camUsable      the camera range is from a fresh frame of a CELL confirmed UP, and the robot isn't moving
     *                       or turning fast
     * @param newFrame       a new camera frame this loop
     * @return true: use the camera range ({@link #rangeIn}) for the speed this loop
     */
    public boolean update(double t, boolean poseTrusted, double poseAtFrameIn, double camDistIn, boolean camUsable,
                          boolean newFrame) {
        expired = false;
        if (!poseTrusted) {
            on = false;
            agree = 0;
            unverified = false;
            return false;
        }
        if (!camUsable || Double.isNaN(poseAtFrameIn) || Double.isNaN(camDistIn)) {
            if (on && t - camT > keepSec + holdMaxSec) {
                on = false;                             // never block for long: the pose again
                agree = 0;
                expired = true;
                unverified = true;                      // only the speed hold is released: no spot drive yet
                verify = 0;
            }
            return on;                                  // the last camera range (or disputed: see disputed())
        }
        double d = Math.abs(camDistIn - poseAtFrameIn);
        if (!on) {
            if (d > enterIn) {
                on = true;
                agree = 0;
            } else if (unverified && newFrame) {
                verify = d < exitIn ? verify + 1 : 0;
                if (verify >= exitFrames) {
                    unverified = false;
                }
            }
        } else if (newFrame) {
            agree = d < exitIn ? agree + 1 : 0;
            if (agree >= exitFrames) {
                on = false;
                unverified = false;
            }
        }
        camRange = camDistIn;
        camT = t;
        return on;
    }

    /** The camera range to use while {@link #update} returns true. */
    public double rangeIn() {
        return camRange;
    }

    /** Camera mode, but no camera range for longer than keepSec: hold the feed (at most holdMaxSec). */
    public boolean disputed(double t) {
        return on && !(t - camT <= keepSec);
    }

    /**
     * After an expired dispute the pose is used for the speed but isn't verified: the automatic SHOT SPOT drive stays
     * stopped until {@code exitFrames} agreeing camera frames, or the driver takes over ({@link #driverTookOver}).
     */
    public boolean spotUnverified() {
        return unverified;
    }

    /** The driver drives by hand or let go of the aim: the spot drive may run again when asked. */
    public void driverTookOver() {
        unverified = false;
    }

    /** The last update ended a dispute that lasted holdMaxSec: the pose is used again. */
    public boolean expired() {
        return expired;
    }
}
