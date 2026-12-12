package org.firstinspires.ftc.teamcode.biobuzz.pp;

/**
 * From the pose: how far the camera is from the target CELL (the flywheel table is keyed by the camera's floor
 * distance, so this matches the camera TeleOp) and which heading points the launcher at it.
 *
 * "Aimed" means the same thing as the camera aim: the camera's bearing to the CELL plus the aim trim is 0 (+ trim turns
 * the robot and the shots LEFT, see HiveVision.Target.bearingDeg). The camera sits on the launcher's side, behind the
 * robot centre, so the robot's back faces the CELL. No FTC SDK dependency: unit-tested (ShotSolverTest).
 */
public final class ShotSolver {
    private ShotSolver() {
    }

    public static final class Aim {
        /** Camera floor distance to the CELL opening now (in). */
        public final double distanceIn;
        /** Heading (CCW deg, alliance frame) at which the robot is aimed. */
        public final double aimHeadingDeg;
        /** Aim heading minus the heading now (CCW +: turn counter-clockwise to aim). */
        public final double errorDeg;

        Aim(double distanceIn, double aimHeadingDeg, double errorDeg) {
            this.distanceIn = distanceIn;
            this.aimHeadingDeg = aimHeadingDeg;
            this.errorDeg = errorDeg;
        }
    }

    /** Where the shot distance (and so the flywheel speed) comes from. */
    public enum DistanceSource {
        POSE("pose"), CAMERA("camera"), CAMERA_FALLBACK("camera (fallback)"),
        CAMERA_DISAGREE("camera (pose/camera disagree)"), NONE("none");

        public final String label;

        DistanceSource(String label) {
            this.label = label;
        }

        /** "pose" or "camera": what a SHOT SPOT distance was measured with (null for NONE). */
        public String kind() {
            return this == POSE ? "pose" : this == NONE ? null : "camera";
        }
    }

    /**
     * @param fromPose     PpConstants.DISTANCE_FROM_POSE: a trusted pose wins over the camera (the camera only corrects
     *                     the pose); false = the old order (the camera whenever it sees the CELL)
     * @param poseTrusted  the Pinpoint is healthy and the position + heading are known (no jump since the last fix)
     * @param poseDistIn   the pose distance (NaN when there is no pose aim)
     * @param camDistIn    the camera distance (NaN when the camera doesn't see our CELL)
     * @param camFreshUp   that camera range is from a fresh frame (RANGE_FRESH_SEC) of a CELL confirmed UP
     * @param disagreeIn   a fresh UP camera range further than this from a trusted pose range wins (an untracked push
     *                     that TagFix still rejects as an outlier), until the pose agrees again
     */
    public static DistanceSource distanceSource(boolean fromPose, boolean poseTrusted, double poseDistIn,
                                                double camDistIn, boolean camFreshUp, double disagreeIn) {
        boolean pose = !Double.isNaN(poseDistIn), camera = !Double.isNaN(camDistIn);
        if (fromPose) {
            if (poseTrusted && pose) {
                return camera && camFreshUp && Math.abs(camDistIn - poseDistIn) > disagreeIn
                        ? DistanceSource.CAMERA_DISAGREE : DistanceSource.POSE;
            }
            return camera ? DistanceSource.CAMERA_FALLBACK : DistanceSource.NONE;
        }
        return camera ? DistanceSource.CAMERA : pose ? DistanceSource.POSE : DistanceSource.NONE;
    }

    /** The distance from {@link #distanceSource}'s choice (NaN for NONE). */
    public static double distance(DistanceSource source, double poseDistIn, double camDistIn) {
        return source == DistanceSource.POSE ? poseDistIn
                : source == DistanceSource.NONE ? Double.NaN : camDistIn;
    }

    /** Floor-plane aim (camera not tilted, CELL at lens height): the trim is a floor angle. */
    public static Aim solve(double x, double y, double headingDeg, double cellX, double cellY, double camBackIn,
                            double camLeftIn, double aimTrimDeg) {
        return solve(x, y, headingDeg, cellX, cellY, camBackIn, camLeftIn, aimTrimDeg, 0, 0);
    }

    /**
     * @param tiltDeg   camera tilt up (CAMERA_TILT_DEG)
     * @param cellUpIn  CELL opening height above the camera lens. The trim is calibrated on the SDK bearing, which is
     *                  measured in the tilted camera's frame: aimed = SDK bearing + trim = 0, as BioBuzz TeleOp's X.
     */
    public static Aim solve(double x, double y, double headingDeg, double cellX, double cellY, double camBackIn,
                            double camLeftIn, double aimTrimDeg, double tiltDeg, double cellUpIn) {
        double h = Math.toDegrees(Math.atan2(cellY - y, cellX - x)) + 180;
        for (int i = 0; i < 40; i++) {                      // a turn moves the SDK bearing by less than 1 deg: converges
            double step = sdkBearing(x, y, h, cellX, cellY, camBackIn, camLeftIn, tiltDeg, cellUpIn) + aimTrimDeg;
            h = FieldPose.norm(h + step);
            if (Math.abs(step) < 1e-6) {
                break;
            }
        }
        double[] cam = camera(x, y, headingDeg, camBackIn, camLeftIn);
        double dist = Math.hypot(cellX - cam[0], cellY - cam[1]);
        return new Aim(dist, h, FieldPose.norm(h - headingDeg));
    }

    /** The bearing the SDK reports for the CELL at this heading (tilted camera frame, CCW / left +). */
    static double sdkBearing(double x, double y, double headingDeg, double cellX, double cellY, double camBackIn,
                             double camLeftIn, double tiltDeg, double cellUpIn) {
        double[] cam = camera(x, y, headingDeg, camBackIn, camLeftIn);
        double ex = cellX - cam[0], ey = cellY - cam[1];
        double axis = Math.toRadians(headingDeg + 180);
        double fwd = ex * Math.cos(axis) + ey * Math.sin(axis);     // along the camera's floor axis
        double left = -ex * Math.sin(axis) + ey * Math.cos(axis);
        double t = Math.toRadians(tiltDeg);
        double lens = fwd * Math.cos(t) + cellUpIn * Math.sin(t);   // along the tilted lens axis
        return Math.toDegrees(Math.atan2(left, lens));
    }

    /** Camera's horizontal bearing to the CELL at this heading (CCW +, 0 = straight out of the robot's back). */
    static double cameraBearing(double x, double y, double headingDeg, double cellX, double cellY, double camBackIn,
                                double camLeftIn) {
        double[] cam = camera(x, y, headingDeg, camBackIn, camLeftIn);
        double toCell = Math.toDegrees(Math.atan2(cellY - cam[1], cellX - cam[0]));
        return FieldPose.norm(toCell - (headingDeg + 180));
    }

    /** Camera lens position on the field. */
    static double[] camera(double x, double y, double headingDeg, double camBackIn, double camLeftIn) {
        double c = Math.cos(Math.toRadians(headingDeg)), s = Math.sin(Math.toRadians(headingDeg));
        return new double[]{x + c * -camBackIn - s * camLeftIn, y + s * -camBackIn + c * camLeftIn};
    }
}
