package org.firstinspires.ftc.teamcode.biobuzz;

/**
 * The hub IMU's heading made flip-safe: on this robot its yaw flips by 180 deg, mostly where it crosses +-90 (diag logs
 * 30 Oct - 9 Nov: ~1290 flips). Fed every loop, it adds up the IMU's turn step by step; a step of more than 90 deg in
 * one loop can't be a turn (the robot turns <= ~300 deg/s), so it is a flip and is taken back (as
 * BioBuzzPedroAutoBase.followHeadingOnImu and PinpointInitCheck). No FTC SDK dependency.
 */
public final class ImuUnwrap {
    private double heading;
    private double prevRaw = Double.NaN;

    /** Starts at {@code startHeadingDeg} (CCW +); the first {@link #update} reading is taken as that heading. */
    public ImuUnwrap(double startHeadingDeg) {
        heading = MecanumMath.normalizeDegrees(startHeadingDeg);
    }

    /** One IMU reading (degrees, CCW +, may be flipped); returns the flip-safe heading. */
    public double update(double rawDeg) {
        if (Double.isNaN(rawDeg) || Double.isInfinite(rawDeg)) {
            return heading;                                     // a bad read: skip it (the next good one is compared
        }                                                       // with the last good one)
        if (!Double.isNaN(prevRaw)) {
            double step = MecanumMath.normalizeDegrees(rawDeg - prevRaw);
            if (Math.abs(step) > 90) {
                step = MecanumMath.normalizeDegrees(step + 180);   // a yaw flip, not a turn
            }
            heading = MecanumMath.normalizeDegrees(heading + step);
        }
        prevRaw = rawDeg;
        return heading;
    }

    public double heading() {
        return heading;
    }
}
