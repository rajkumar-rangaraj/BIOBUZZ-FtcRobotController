package org.firstinspires.ftc.teamcode.biobuzz.pp;

/**
 * SHOT SPOT decisions for TeleOp PP. No FTC SDK dependency: unit-tested (ShotSpotTest).
 */
public final class ShotSpot {
    private ShotSpot() {
    }

    /**
     * The saved spot speed replaces the table speed: aiming at the spot's CELL, the auto speed (not a D-pad preset), the
     * spot not given up this volley, and the robot within {@code windowIn} of the saved distance.
     */
    public static boolean useSavedSpeed(boolean aiming, boolean spotForCell, boolean manual, boolean spotGaveWay,
                                        double distanceIn, double spotRangeIn, double windowIn) {
        return aiming && spotForCell && !manual && !spotGaveWay && !Double.isNaN(distanceIn)
                && Math.abs(distanceIn - spotRangeIn) <= windowIn;
    }

    /** "spot saved with <source>" when the distance now comes from another source than the saved one, else null. */
    public static String sourceWarning(String savedKind, String currentKind) {
        return savedKind == null || currentKind == null || savedKind.equals(currentKind) ? null
                : "spot saved with " + savedKind;
    }

    /**
     * The distance in use is stale: a camera distance (fallback, or the pose/camera dispute) not from a fresh frame this
     * loop. The automatic SHOT SPOT drive must not move on it (a frozen reading drives past the spot).
     */
    public static boolean rangeStale(ShotSolver.DistanceSource source, boolean cameraFresh) {
        return source == ShotSolver.DistanceSource.NONE || (source != ShotSolver.DistanceSource.POSE && !cameraFresh);
    }
}
