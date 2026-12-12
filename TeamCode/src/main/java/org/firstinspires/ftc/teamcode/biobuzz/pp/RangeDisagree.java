package org.firstinspires.ftc.teamcode.biobuzz.pp;

/**
 * Trusted pose vs a fresh camera range of a CELL confirmed UP: the camera range is used once they are more than
 * {@code enterIn} apart (an untracked push TagFix still rejects), and the pose again only after {@code exitFrames} new
 * camera frames in a row within {@code exitIn} (no flipping around the edge). A missed camera frame keeps the last
 * camera range for up to {@code keepSec}; after that, still unresolved, the range is DISPUTED: no ball goes (not on the
 * disputed pose) until a fresh camera range or the agreeing frames. No FTC SDK dependency: unit-tested (ShotSolverTest).
 */
public class RangeDisagree {
    private final double enterIn, exitIn, keepSec;
    private final int exitFrames;
    private boolean on = false;
    private int agree = 0;
    private double camRange = Double.NaN, camT = Double.NaN;

    public RangeDisagree(double enterIn, double exitIn, int exitFrames, double keepSec) {
        this.enterIn = enterIn;
        this.exitIn = exitIn;
        this.exitFrames = exitFrames;
        this.keepSec = keepSec;
    }

    public static RangeDisagree standard() {
        return new RangeDisagree(PpConstants.RANGE_DISAGREE_IN, PpConstants.RANGE_AGREE_IN,
                PpConstants.RANGE_AGREE_FRAMES, PpConstants.RANGE_KEEP_SEC);
    }

    /**
     * @param t           seconds
     * @param poseTrusted POSE mode
     * @param camFreshUp  the camera range is from a fresh frame of a CELL confirmed UP
     * @param newFrame    a new camera frame this loop
     * @return true: use the camera range ({@link #rangeIn}) for the speed this loop
     */
    public boolean update(double t, boolean poseTrusted, double poseDistIn, double camDistIn, boolean camFreshUp,
                          boolean newFrame) {
        if (!poseTrusted) {
            on = false;
            agree = 0;
            return false;
        }
        boolean camOk = camFreshUp && !Double.isNaN(poseDistIn) && !Double.isNaN(camDistIn);
        if (!camOk) {
            return on;                                  // the last camera range (or disputed: see disputed())
        }
        double d = Math.abs(camDistIn - poseDistIn);
        if (!on) {
            if (d > enterIn) {
                on = true;
                agree = 0;
            }
        } else if (newFrame) {
            agree = d < exitIn ? agree + 1 : 0;
            if (agree >= exitFrames) {
                on = false;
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

    /** Camera mode, but no camera range for longer than keepSec: hold the feed. */
    public boolean disputed(double t) {
        return on && !(t - camT <= keepSec);
    }
}
