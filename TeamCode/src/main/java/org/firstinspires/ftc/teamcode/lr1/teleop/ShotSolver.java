package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.logic.PoseMath;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;

/**
 * Shot solution for one loop: turret angle, flywheel RPM and the "may this shot score" gates, with shoot-on-move.
 * Pure Java (unit tested).
 *
 * <b>Virtual goal:</b> a ball leaves with the robot's field velocity added, so aim and pick the RPM for
 * {@code goal - v_robot * tof(distance)}; the distance depends on the virtual goal, so iterate
 * ({@link TeleOpConfig#leadIterations}, converges in 2-3 for robot speeds << ball speed).
 * <b>Yaw / motion rate:</b> the wanted turret rate (bearing rate of the virtual goal from the translation, minus the
 * robot yaw rate) is fed forward ({@link #turretRateDegS}) and the aim looks {@link TeleOpConfig#turretLeadS} ahead.
 * NaN anywhere in = {@link #valid} false (nothing NaN leaves this class as a command: rpm 0, target NaN).
 */
public class ShotSolver {
    // ---- outputs of the last solve ----
    public boolean valid;
    public double goalX, goalY;              // virtual goal (Pedro in)
    public double distanceIn, realDistanceIn, tofS, rpm;
    /** wanted turret angle, unwrapped (0 .. 360) and the legal one inside the soft limits */
    public double turretWantedDeg, turretLegalDeg;
    /** wanted turret rate (deg/s, + = angle up): feedforward */
    public double turretRateDegS;
    public boolean turretInRange, distanceOk, speedOk, yawOk, offAxisOk;
    public double speedInPerS, yawRateDegS, offAxisDeg, offAxisMaxDeg;

    /**
     * @param x,y,headingRad   robot pose (Pedro in, rad)
     * @param vx,vy            robot field velocity (in/s)
     * @param yawRateRadS      robot yaw rate (rad/s, CCW +)
     * @param cell             target CELL (its heading = the direction the opening faces)
     * @param trimDeg          driver aim trim (deg, added to the turret angle)
     */
    public ShotSolver solve(double x, double y, double headingRad, double vx, double vy, double yawRateRadS,
                            FieldConstants.Pose cell, ShotTable table, TeleOpConfig cfg, double trimDeg) {
        valid = finite(x, y, headingRad, vx, vy, yawRateRadS, trimDeg) && cell != null;
        if (!valid) {
            clear();
            return this;
        }
        double gx = cell.x, gy = cell.y;
        realDistanceIn = Math.hypot(cell.x - x, cell.y - y);
        double tof = 0;
        if (cfg.leadEnabled) {
            for (int i = 0; i < Math.max(1, cfg.leadIterations); i++) {
                double d = Math.hypot(gx - x, gy - y);
                tof = table.tofAt(d);
                if (!Double.isFinite(tof)) {
                    tof = 0;
                }
                gx = cell.x - vx * tof;
                gy = cell.y - vy * tof;
            }
        }
        goalX = gx;
        goalY = gy;
        tofS = tof;
        distanceIn = Math.hypot(gx - x, gy - y);
        rpm = table.rpmAt(distanceIn);

        // bearing rate of a fixed point seen from a robot moving at v: (rx * -vy - ry * -vx) / r^2
        double rx = gx - x, ry = gy - y, r2 = Math.max(1e-6, rx * rx + ry * ry);
        double bearingRate = (-rx * vy + ry * vx) / r2;
        turretRateDegS = Math.toDegrees(bearingRate - yawRateRadS);
        double aim = TurretMath.aimDeg(x, y, headingRad, gx, gy) + trimDeg + turretRateDegS * cfg.turretLeadS;
        turretWantedDeg = TurretMath.wrap360(aim);
        turretLegalDeg = TurretMath.legalTarget(turretWantedDeg);
        turretInRange = TurretMath.withinSoftLimits(turretWantedDeg);

        speedInPerS = Math.hypot(vx, vy);
        yawRateDegS = Math.toDegrees(yawRateRadS);
        speedOk = speedInPerS <= cfg.maxShotSpeedInPerS;
        yawOk = Math.abs(yawRateDegS) <= cfg.maxShotYawRateDegS;
        distanceOk = distanceIn >= table.minDistance() - cfg.tableMarginIn
                && distanceIn <= table.maxDistance() + cfg.tableMarginIn;
        // angle between the opening's axis and the line CELL -> robot (real positions)
        offAxisDeg = Math.toDegrees(Math.abs(PoseMath.wrapPi(Math.atan2(y - cell.y, x - cell.x) - cell.headingRad)));
        offAxisMaxDeg = cfg.maxOffAxisDeg;
        offAxisOk = offAxisDeg <= cfg.maxOffAxisDeg;
        return this;
    }

    /** every gate of the geometry passes (the caller adds flywheel ready + turret aimed + interlocks) */
    public boolean geometryOk() {
        return valid && turretInRange && distanceOk && speedOk && yawOk && offAxisOk;
    }

    /** first failing geometry gate, for the driver screen; null = all pass */
    public String geometryProblem() {
        if (!valid) {
            return "NO POSE";
        }
        if (!turretInRange) {
            return String.format(java.util.Locale.US, "TARGET OUT OF TURRET RANGE (%.0f deg) - turn the robot",
                    turretWantedDeg);
        }
        if (!distanceOk) {
            return String.format(java.util.Locale.US, "DISTANCE %.0f in outside the shot table", distanceIn);
        }
        if (!offAxisOk) {
            return String.format(java.util.Locale.US, "%.0f deg off the CELL axis (max %.0f)", offAxisDeg, offAxisMaxDeg);
        }
        if (!speedOk) {
            return String.format(java.util.Locale.US, "TOO FAST %.0f in/s", speedInPerS);
        }
        if (!yawOk) {
            return String.format(java.util.Locale.US, "TURNING %.0f deg/s", yawRateDegS);
        }
        return null;
    }

    private void clear() {
        goalX = goalY = distanceIn = realDistanceIn = tofS = Double.NaN;
        turretWantedDeg = turretLegalDeg = Double.NaN;
        rpm = 0;
        turretRateDegS = 0;
        speedInPerS = yawRateDegS = offAxisDeg = Double.NaN;
        turretInRange = distanceOk = speedOk = yawOk = offAxisOk = false;
    }

    static boolean finite(double... v) {
        for (double d : v) {
            if (!Double.isFinite(d)) {
                return false;
            }
        }
        return true;
    }
}
