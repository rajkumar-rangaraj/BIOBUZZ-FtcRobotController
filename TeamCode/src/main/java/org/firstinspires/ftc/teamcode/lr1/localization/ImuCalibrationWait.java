package org.firstinspires.ftc.teamcode.lr1.localization;

/**
 * HOLD A in INIT (review 4 #4): the Pinpoint IMU is recalibrated (robot still) and the start pose is written only
 * after the calibration: at least {@link #MIN_WAIT_S} after the command (the goBILDA driver: ~0.25 s, the status may
 * still read READY right after the command) AND with the device READY again. Until then the localizer is unhealthy.
 * Pure Java.
 */
public class ImuCalibrationWait {
    public static final double MIN_WAIT_S = 0.3;

    private double startT = Double.NaN;

    /** the calibration command was just sent */
    public void start(double t) {
        startT = t;
    }

    public boolean pending() {
        return !Double.isNaN(startT);
    }

    /** @return true ONCE, when the start pose may be written */
    public boolean update(double t, boolean ready) {
        if (Double.isNaN(startT) || !(t - startT >= MIN_WAIT_S) || !ready) {
            return false;
        }
        startT = Double.NaN;
        return true;
    }

    public void cancel() {
        startT = Double.NaN;
    }
}
