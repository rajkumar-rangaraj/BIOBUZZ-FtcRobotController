package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * 5 Dec: speed for a straight drive of a fixed distance (LR1 Straight Line Test). Full {@link #cruise} power until
 * {@link #slowIn} inches before the end, then slower in proportion to what is left (never below {@link #minPower}, so
 * the robot always arrives); 0 once the distance is reached. Speeding up is limited by DriveRamp. Pure Java.
 */
public class StraightProfile {
    public double cruise = 0.45, minPower = 0.12, slowIn = 15.0;

    /** @return power magnitude (0..cruise) for the inches already travelled */
    public double power(double travelledIn, double targetIn) {
        double left = targetIn - travelledIn;
        if (left <= 0) {
            return 0;
        }
        return Math.max(minPower, Math.min(cruise, cruise * left / slowIn));
    }
}
