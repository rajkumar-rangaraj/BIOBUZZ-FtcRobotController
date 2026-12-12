package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.logic.PoseMath;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;

/**
 * Shot solution for one loop: turret angle, flywheel RPM and the "may this shot score" gates, with shoot-on-move.
 * Pure Java (unit tested). Review 1 Dec (#6):
 * <ul>
 *   <li>everything is computed from the TURRET AXIS ({@link TeleOpConfig#turretAxisFwdIn} from the tracking centre)
 *       at the predicted RELEASE pose (now + {@link TeleOpConfig#releaseLeadS}: position + v t, heading + w t);</li>
 *   <li>the table distance = axis distance - {@link TeleOpConfig#tableAxisOffsetIn} (ShotTableData's definition:
 *       robot centre facing the CELL, axis 42 mm behind it);</li>
 *   <li><b>virtual goal</b> {@code goal - v_robot * tof(table distance)}, iterated until it moves less than
 *       {@link TeleOpConfig#leadTolIn} (cap {@link TeleOpConfig#leadIterations});</li>
 *   <li>a (virtual) distance outside the table is NOT ok ({@link #distanceOk}): the RPM is then the clamped end value
 *       for spinning only, never for a shot;</li>
 *   <li>the wanted turret rate (bearing rate of the virtual goal from the translation, minus the yaw rate) is fed
 *       forward ({@link #turretRateDegS}).</li>
 * </ul>
 * NaN anywhere in = {@link #valid} false (nothing NaN leaves this class as a command: rpm 0, target NaN).
 */
public class ShotSolver {
    // ---- outputs of the last solve ----
    public boolean valid;
    public double goalX, goalY;              // virtual goal (Pedro in)
    /** release-time turret axis (Pedro in) */
    public double axisX, axisY;
    /** table distances (axis - 42 mm): to the virtual goal / to the real CELL */
    public double distanceIn, realDistanceIn, tofS, rpm;
    public int iterations;
    /** wanted turret angle in the turret window (TurretMath.toRange: -180 .. 180) and the legal one inside the soft limits */
    public double turretWantedDeg, turretLegalDeg;
    /** wanted turret rate (deg/s, + = angle up): feedforward */
    public double turretRateDegS;
    public boolean turretInRange, distanceOk, speedOk, yawOk, offAxisOk;
    public double speedInPerS, yawRateDegS, offAxisDeg, offAxisMaxDeg;

    /**
     * @param x,y,headingRad   robot pose = Pinpoint tracking centre (Pedro in, rad)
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
        // predicted release pose, then the turret axis there
        double tr = Math.max(0, cfg.releaseLeadS);
        double hr = headingRad + yawRateRadS * tr;
        double ax = x + vx * tr + Math.cos(hr) * cfg.turretAxisFwdIn;
        double ay = y + vy * tr + Math.sin(hr) * cfg.turretAxisFwdIn;
        axisX = ax;
        axisY = ay;
        realDistanceIn = Math.hypot(cell.x - ax, cell.y - ay) - cfg.tableAxisOffsetIn;
        double gx = cell.x, gy = cell.y, tof = 0;
        iterations = 0;
        if (cfg.leadEnabled) {
            for (int i = 0; i < Math.max(1, cfg.leadIterations); i++) {
                iterations++;
                double d = Math.hypot(gx - ax, gy - ay) - cfg.tableAxisOffsetIn;
                tof = table.tofAt(d);
                if (!Double.isFinite(tof)) {
                    tof = 0;
                }
                double nx = cell.x - vx * tof, ny = cell.y - vy * tof;
                double moved = Math.hypot(nx - gx, ny - gy);
                gx = nx;
                gy = ny;
                if (moved < cfg.leadTolIn) {
                    break;
                }
            }
        }
        goalX = gx;
        goalY = gy;
        tofS = tof;
        distanceIn = Math.hypot(gx - ax, gy - ay) - cfg.tableAxisOffsetIn;
        rpm = table.rpmAt(distanceIn);

        // bearing rate of a fixed point seen from a robot moving at v: (rx * -vy - ry * -vx) / r^2
        double rx = gx - ax, ry = gy - ay, r2 = Math.max(1e-6, rx * rx + ry * ry);
        double bearingRate = (-rx * vy + ry * vx) / r2;
        turretRateDegS = Math.toDegrees(bearingRate - yawRateRadS);
        double aim = TurretMath.aimDeg(ax, ay, hr, gx, gy) + trimDeg + turretRateDegS * cfg.turretLeadS;
        turretWantedDeg = TurretMath.toRange(aim);
        turretLegalDeg = TurretMath.legalTarget(turretWantedDeg);
        turretInRange = TurretMath.withinSoftLimits(turretWantedDeg);

        speedInPerS = Math.hypot(vx, vy);
        yawRateDegS = Math.toDegrees(yawRateRadS);
        speedOk = speedInPerS <= cfg.maxShotSpeedInPerS;
        yawOk = Math.abs(yawRateDegS) <= cfg.maxShotYawRateDegS;
        // strict: a virtual shot outside the table would use a clamped (wrong) RPM
        distanceOk = distanceIn >= table.minDistance() - cfg.tableMarginIn
                && distanceIn <= table.maxDistance() + cfg.tableMarginIn
                && realDistanceIn >= table.minDistance() - cfg.tableMarginIn;
        // angle between the opening's axis and the line CELL -> turret axis
        offAxisDeg = Math.toDegrees(Math.abs(PoseMath.wrapPi(Math.atan2(ay - cell.y, ax - cell.x) - cell.headingRad)));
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
        goalX = goalY = axisX = axisY = distanceIn = realDistanceIn = tofS = Double.NaN;
        iterations = 0;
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
