package org.firstinspires.ftc.teamcode.lr1.localization;

/**
 * Contract between the TeleOp (branch lr1) and the localization work (branch lr1-loc). Field frame = Pedro Pathing 3
 * field coordinates in INCHES and RADIANS (same as the AUTO / Pedro code). The implementation fuses the goBILDA
 * Pinpoint (continuous) with AprilTag fixes from the turret camera when they are trustworthy, and lets the driver
 * reset to the known start pose.
 */
public interface LR1Localizer {
    /** call once per loop, after clearing the bulk cache */
    void update();

    double xIn();

    double yIn();

    /** field heading (rad, CCW +) used by field-centric drive and turret aim */
    double headingRad();

    /** robot velocity in the field frame (in/s) - for shoot-on-move */
    double vxInPerS();

    double vyInPerS();

    /** false = do not trust the pose (Pinpoint not READY, NaN, a big unexplained jump) */
    boolean isHealthy();

    /** one short line for telemetry: source, last tag fix age, number of fixes */
    String status();

    /** set the pose exactly (inches, radians) */
    void resetTo(double xIn, double yIn, double headingRad);

    /** driver button: the robot is back on its start mark -> pose = the configured start pose */
    void resetToStart();

    /**
     * INIT, robot STILL on the start mark: recalibrate the Pinpoint IMU, then (once it is READY again) set the start
     * pose. Unhealthy until the pose is written. Default: just the start pose.
     */
    default void calibrateAtStart() {
        resetToStart();
    }

    /** end of the OpMode: release the camera etc.; never throws */
    default void close() {
    }
}
