package org.firstinspires.ftc.teamcode.biobuzz;

/**
 * Mecanum math with no FTC SDK dependency, so it can be unit-tested on a laptop.
 *
 * Wheels must be in the standard "X" layout: seen from ABOVE, the roller lines form an X.
 * forward + = intake side, strafeRight + = robot right, turnCw + = clockwise seen from above.
 */
public final class MecanumMath {
    private MecanumMath() {
    }

    public static final int LF = 0;
    public static final int RF = 1;
    public static final int LB = 2;
    public static final int RB = 3;

    /** Wheel powers {LF, RF, LB, RB}; scaled down together if any would exceed 1, then multiplied by scale. */
    public static double[] wheelPowers(double forward, double strafeRight, double turnCw, double scale) {
        double[] p = {
                forward + strafeRight + turnCw,
                forward - strafeRight - turnCw,
                forward - strafeRight + turnCw,
                forward + strafeRight - turnCw
        };
        double max = 1.0;
        for (double v : p) {
            max = Math.max(max, Math.abs(v));
        }
        for (int i = 0; i < 4; i++) {
            p[i] = p[i] / max * scale;
        }
        return p;
    }

    /**
     * TeleOp mixing (DRIVE_TRANSLATION_FIRST): driving comes first and the turn is added on top. Only when a wheel would
     * go past 1 is the turn cut, never below {@code minTurnFraction} of what was asked; if a wheel is still past 1 all
     * of it is scaled down together. A translation alone past 1 (full diagonal) is scaled down by itself first.
     * Wheel powers {LF, RF, LB, RB}, then multiplied by scale.
     */
    public static double[] wheelPowersTranslationFirst(double forward, double strafeRight, double turnCw, double scale,
                                                       double minTurnFraction) {
        double[] tr = {forward + strafeRight, forward - strafeRight, forward - strafeRight, forward + strafeRight};
        double[] sign = {1, -1, 1, -1};
        double trMax = 1.0;
        for (double v : tr) {
            trMax = Math.max(trMax, Math.abs(v));
        }
        double k = 1.0;                                         // fraction of the turn that fits on every wheel
        for (int i = 0; i < 4; i++) {
            tr[i] /= trMax;
            double c = sign[i] * turnCw;
            if (c > 0) {
                k = Math.min(k, (1 - tr[i]) / c);
            } else if (c < 0) {
                k = Math.min(k, (1 + tr[i]) / -c);
            }
        }
        k = Math.max(k, Math.max(0, Math.min(1, minTurnFraction)));
        double[] p = new double[4];
        double max = 1.0;
        for (int i = 0; i < 4; i++) {
            p[i] = tr[i] + sign[i] * turnCw * k;
            max = Math.max(max, Math.abs(p[i]));
        }
        for (int i = 0; i < 4; i++) {
            p[i] = p[i] / max * scale;
        }
        return p;
    }

    /** Robot travel implied by the wheel values {LF, RF, LB, RB} (ticks, inches or speeds). */
    public static double forward(double[] w) {
        return (w[LF] + w[RF] + w[LB] + w[RB]) / 4.0;
    }

    public static double strafeRight(double[] w) {
        return (w[LF] - w[RF] - w[LB] + w[RB]) / 4.0;
    }

    public static double turnCw(double[] w) {
        return (w[LF] - w[RF] + w[LB] - w[RB]) / 4.0;
    }

    /** Wraps any angle to (-180, 180]. */
    public static double normalizeDegrees(double deg) {
        double a = deg % 360.0;
        if (a <= -180) {
            a += 360;
        } else if (a > 180) {
            a -= 360;
        }
        return a;
    }

    /**
     * Field-centric driving: the stick's "away from the drivers" / "to the drivers' right" command, turned into the
     * robot's forward / strafe-right command.
     *
     * @param awayFromDrivers stick up (+) = away from the drivers
     * @param driversRight    stick right (+) = to the drivers' right
     * @param headingDeg      robot heading relative to the drivers: 0 = intake away from them, counter-clockwise +
     * @return {forward, strafeRight} for {@link #wheelPowers}
     */
    public static double[] driverToRobot(double awayFromDrivers, double driversRight, double headingDeg) {
        double h = Math.toRadians(headingDeg);
        double c = Math.cos(h), s = Math.sin(h);
        return new double[]{awayFromDrivers * c - driversRight * s, awayFromDrivers * s + driversRight * c};
    }
}
