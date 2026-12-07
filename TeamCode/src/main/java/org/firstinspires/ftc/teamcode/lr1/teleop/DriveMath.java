package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.logic.MecanumMix;

/**
 * Stick -> wheel powers for one driver. Pure Java (unit tested).
 * <ul>
 *   <li>FIELD-centric: the left stick pushes the robot in the DRIVER's directions (away from the driver = the
 *       alliance's {@link FieldConstants#driverForwardRad} direction) whatever the robot heading;</li>
 *   <li>ROBOT-centric (fallback: localizer unhealthy or the driver's BACK toggle): stick forward = robot forward
 *       (intake side).</li>
 * </ul>
 * Output order {FL, FR, BL, BR} ({@link MecanumMix}); a NaN heading never reaches the wheels (robot-centric then).
 */
public final class DriveMath {
    private DriveMath() {
    }

    public static double deadband(double v, double db) {
        if (!Double.isFinite(v) || Math.abs(v) < db) {
            return 0;
        }
        return Math.signum(v) * (Math.abs(v) - db) / (1 - db);
    }

    /**
     * Driver frame (forward = away from the driver, left = driver's left) -> robot frame {forward, left}.
     *
     * @param headingRad      robot field heading
     * @param driverForwardRad field direction the driver calls forward
     */
    public static double[] fieldToRobot(double forward, double left, double headingRad, double driverForwardRad) {
        // driver frame -> field frame
        double c0 = Math.cos(driverForwardRad), s0 = Math.sin(driverForwardRad);
        double fx = forward * c0 - left * s0, fy = forward * s0 + left * c0;
        // field frame -> robot frame
        double c = Math.cos(headingRad), s = Math.sin(headingRad);
        return new double[]{fx * c + fy * s, -fx * s + fy * c};
    }

    /**
     * @param lx,ly,rx   gamepad left stick x / y and right stick x (raw: stick up = -1, right = +1)
     * @param fieldCentric  use the heading (false = robot-centric)
     * @return wheel powers {FL, FR, BL, BR}
     */
    public static double[] drive(double lx, double ly, double rx, boolean fieldCentric, double headingRad,
                                 double driverForwardRad, boolean slow, TeleOpConfig cfg) {
        double forward = -deadband(ly, cfg.stickDeadband);
        double left = -deadband(lx, cfg.stickDeadband);
        double ccw = -deadband(rx, cfg.stickDeadband) * cfg.turnScale;
        if (fieldCentric && Double.isFinite(headingRad) && Double.isFinite(driverForwardRad)) {
            double[] r = fieldToRobot(forward, left, headingRad, driverForwardRad);
            forward = r[0];
            left = r[1];
        }
        double scale = slow ? cfg.slowScale : 1.0;
        double[] p = MecanumMix.mix(forward, left, ccw);
        for (int i = 0; i < p.length; i++) {
            p[i] *= scale;
        }
        return p;
    }

    /**
     * D-pad = FULL speed (every LR TeleOp): up / down / left / right in the driver's frame when field-centric (else the
     * robot's), the fastest wheel at 1.0. Wheel powers {FL, FR, BL, BR}; all 0 when nothing (or two opposite ones) is
     * held.
     */
    public static double[] dpadFull(boolean up, boolean down, boolean left, boolean right, boolean fieldCentric,
                                    double headingRad, double driverForwardRad) {
        double f = (up ? 1 : 0) - (down ? 1 : 0), l = (left ? 1 : 0) - (right ? 1 : 0);
        if (fieldCentric && (f != 0 || l != 0) && Double.isFinite(headingRad) && Double.isFinite(driverForwardRad)) {
            double[] r = fieldToRobot(f, l, headingRad, driverForwardRad);
            f = r[0];
            l = r[1];
        }
        double[] p = MecanumMix.mix(f, l, 0);
        double max = 0;
        for (double v : p) {
            max = Math.max(max, Math.abs(v));
        }
        for (int i = 0; i < 4; i++) {
            p[i] = max > 1e-9 ? p[i] / max : 0;
        }
        return p;
    }
}
