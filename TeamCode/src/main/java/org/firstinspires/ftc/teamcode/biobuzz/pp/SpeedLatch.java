package org.firstinspires.ftc.teamcode.biobuzz.pp;

/**
 * The flywheel target (trim included) during a volley: held while a pocket turns, so the target can't change under a ball that is
 * being fed. The speed held is the one commanded when the pocket STARTED (the loop before the feeder reports it
 * moving). Between pockets a new speed is let through; the next pocket then waits for the flywheel to be ready and
 * settled at it (LauncherGate + FlywheelSettle). No FTC SDK dependency: unit-tested (ShotSpotTest).
 */
public class SpeedLatch {
    private double last = Double.NaN;
    private double latched = Double.NaN;

    /**
     * @param hold true while a pocket turns (or the volley has no distance)
     * @param base the target wanted this loop
     * @return the target to command
     */
    public double update(boolean hold, double base) {
        if (hold) {
            if (Double.isNaN(latched)) {
                latched = Double.isNaN(last) ? base : last;
            }
            return latched;
        }
        latched = Double.NaN;
        last = base;
        return base;
    }

    /** Hold the target: a pocket turns (even after the volley was cancelled), or the volley has no distance. */
    public static boolean hold(boolean volleyOn, boolean pocketMoving, boolean noDistance) {
        return pocketMoving || (volleyOn && noDistance);
    }

    /** The flywheel runs: aiming / volley, a pocket still turning (a cancel stops it after that pocket), or pre-spin. */
    public static boolean spin(boolean aiming, boolean pocketMoving, boolean prespin) {
        return aiming || pocketMoving || prespin;
    }
}
