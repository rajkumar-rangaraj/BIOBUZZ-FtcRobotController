package org.firstinspires.ftc.teamcode.biobuzz.pp;

/**
 * Trusted pose vs a fresh camera range of a CELL confirmed UP: the camera range is used once they are more than
 * {@code enterIn} apart (an untracked push TagFix still rejects), and the pose again only after {@code exitFrames} new
 * camera frames in a row within {@code exitIn} (no flipping around the edge). While no usable camera range is in view
 * the pose is used, but the state is kept. No FTC SDK dependency: unit-tested (ShotSolverTest).
 */
public class RangeDisagree {
    private final double enterIn, exitIn;
    private final int exitFrames;
    private boolean on = false;
    private int agree = 0;

    public RangeDisagree(double enterIn, double exitIn, int exitFrames) {
        this.enterIn = enterIn;
        this.exitIn = exitIn;
        this.exitFrames = exitFrames;
    }

    public static RangeDisagree standard() {
        return new RangeDisagree(PpConstants.RANGE_DISAGREE_IN, PpConstants.RANGE_AGREE_IN,
                PpConstants.RANGE_AGREE_FRAMES);
    }

    /**
     * @param poseTrusted POSE mode
     * @param camFreshUp  the camera range is from a fresh frame of a CELL confirmed UP
     * @param newFrame    a new camera frame this loop
     * @return true: use the camera range for the speed this loop
     */
    public boolean update(boolean poseTrusted, double poseDistIn, double camDistIn, boolean camFreshUp,
                          boolean newFrame) {
        if (!poseTrusted) {
            on = false;
            agree = 0;
            return false;
        }
        if (!camFreshUp || Double.isNaN(poseDistIn) || Double.isNaN(camDistIn)) {
            return false;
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
        return on;
    }
}
