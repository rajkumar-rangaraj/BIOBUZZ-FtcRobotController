package org.firstinspires.ftc.teamcode.lr1.pedro;

/**
 * Speed fraction for one Pedro leg (pure Java, unit tested).
 *
 * Why: Pedro 3 Foresight drives along a path OPEN LOOP: power = coast kV x target speed (Foresight.coast(),
 * Controller.proportionalFeedforward - no static-friction term, no speed feedback; the translational PIDs only correct
 * the error ACROSS the path). target speed = maxPathSpeed x the top speed in that direction (Mecanum.interpolateVelocity).
 * kV comes from the Foresight Tuner's FORWARD test only, so sideways at 0.30 LR1 gets 0.0129 x 0.30 x 60 = 0.23 power -
 * too little to break the strafe friction of a 15.8 kg robot with miter-gear drives (6 Dec tour: 2.7 in/s, then stuck).
 *
 * This raises the fraction of a mostly-sideways leg until Pedro's drive power reaches {@code minSidewaysPower} (the
 * Foresight Tuner's own strafe test ran at 0.40 and moved the robot). Forward / back legs keep {@code base}.
 * OFF by default (LR1PedroConstants.SIDEWAYS_BOOST): under the hub's speed control (DRIVE_RUN_MODE) the power
 * sets a wheel SPEED, so friction no longer eats it; the 0.23 above only starves the robot on RAW power.
 */
public final class LegSpeed {
    private LegSpeed() {
    }

    /** a leg within ~45 deg of straight sideways counts as sideways */
    public static final double SIDEWAYS_SIN = 0.7;

    /** Pedro's top speed for travel at {@code travelRad} from the robot's heading (Mecanum.interpolateVelocity) */
    public static double topSpeed(double travelRad, double vForward, double vStrafe) {
        return 1.0 / (Math.abs(Math.cos(travelRad)) / vForward + Math.abs(Math.sin(travelRad)) / vStrafe);
    }

    /**
     * @param base             the normal fraction of top speed (maxPathSpeed)
     * @param travelRad        direction of travel minus the robot heading (0 = forward, pi/2 = left)
     * @param kV               Foresight coast kV (power per in/s)
     * @param minSidewaysPower Pedro drive power a sideways leg must get (0 = no boost)
     * @return the fraction to pass to maxPathSpeed.at(), never above 1
     */
    public static double fraction(double base, double travelRad, double kV, double vForward, double vStrafe,
                                  double minSidewaysPower) {
        if (Math.abs(Math.sin(travelRad)) < SIDEWAYS_SIN) {
            return base;
        }
        double power = kV * base * topSpeed(travelRad, vForward, vStrafe);
        if (power >= minSidewaysPower) {
            return base;
        }
        return Math.min(1.0, minSidewaysPower / (kV * topSpeed(travelRad, vForward, vStrafe)));
    }
}
