package org.firstinspires.ftc.teamcode.lr1.localization;

import static org.firstinspires.ftc.teamcode.lr1.localization.LocalizationConfig.*;

/**
 * Tag -> camera -> turret -> robot -> field transforms for the portrait C270 on the turret. Pure Java (unit-tested).
 *
 * Chain (all horizontal vectors {forward, left}, field vectors {x, y}):
 * <pre>
 *   sensor (SDK ftcPose: x = image right, y = lens axis, z = image up)
 *     --roll (portrait)-->  camera body {right, fwd, up}   (up = perpendicular to the lens axis, tilted)
 *     --tilt 25 deg up-->   camera yaw frame {fwd, left} + height above the lens
 *     --turret angle-->     robot frame: lens = turret axis + R(turret) * lens-in-turret
 *     --Pinpoint heading--> field frame
 * </pre>
 * Only the CELL opening's POSITION is used (the cluster orientation depends on the HIVE tip): the heading always comes
 * from the Pinpoint IMU, which is far better than a camera heading.
 */
public final class CameraGeometry {
    private CameraGeometry() {
    }

    /** Camera mounting; {@link #standard()} = LocalizationConfig. */
    public static final class Mount {
        public final double axisFwd, axisLeft, camFwd, camLeft, camHeight, tiltDeg, rollDeg, turretSign;

        public Mount(double axisFwd, double axisLeft, double camFwd, double camLeft, double camHeight, double tiltDeg,
                     double rollDeg, double turretSign) {
            this.axisFwd = axisFwd;
            this.axisLeft = axisLeft;
            this.camFwd = camFwd;
            this.camLeft = camLeft;
            this.camHeight = camHeight;
            this.tiltDeg = tiltDeg;
            this.rollDeg = rollDeg;
            this.turretSign = turretSign;
        }
    }

    public static Mount standard() {
        return new Mount(TURRET_AXIS_FWD_IN, TURRET_AXIS_LEFT_IN, CAM_FWD_IN, CAM_LEFT_IN, CAM_HEIGHT_IN, CAM_TILT_DEG,
                CAM_ROLL_DEG, TURRET_SIGN);
    }

    /**
     * Sensor -> camera body. Roll = clockwise seen from behind: the sensor's right edge points at
     * cos(roll) right - sin(roll) up, its top edge at sin(roll) right + cos(roll) up (roll 90: image right = down,
     * image top = right, i.e. the floor on the RIGHT edge of the raw frame).
     *
     * @return {right, fwd, up}
     */
    public static double[] sensorToBody(double sx, double sy, double sz, double rollDeg) {
        double c = Math.cos(Math.toRadians(rollDeg)), s = Math.sin(Math.toRadians(rollDeg));
        return new double[]{sx * c + sz * s, sy, -sx * s + sz * c};
    }

    /** inverse of {@link #sensorToBody}: {sx, sy, sz} */
    public static double[] bodyToSensor(double right, double fwd, double up, double rollDeg) {
        double c = Math.cos(Math.toRadians(rollDeg)), s = Math.sin(Math.toRadians(rollDeg));
        return new double[]{right * c - up * s, fwd, right * s + up * c};
    }

    /** camera body -> {horizontal forward along the camera yaw, left, height above the lens} for a lens tilted up */
    public static double[] bodyToLevel(double right, double fwd, double up, double tiltDeg) {
        double c = Math.cos(Math.toRadians(tiltDeg)), s = Math.sin(Math.toRadians(tiltDeg));
        return new double[]{fwd * c - up * s, -right, fwd * s + up * c};
    }

    public static double[] levelToBody(double fwdH, double left, double height, double tiltDeg) {
        double c = Math.cos(Math.toRadians(tiltDeg)), s = Math.sin(Math.toRadians(tiltDeg));
        return new double[]{-left, fwdH * c + height * s, -fwdH * s + height * c};
    }

    /** camera yaw in the robot frame (rad, CCW +) */
    public static double cameraYawRad(Mount m, double turretDeg) {
        return Math.toRadians(m.turretSign * turretDeg);
    }

    /** lens position in the robot frame {fwd, left} */
    public static double[] lensInRobot(Mount m, double turretDeg) {
        double a = cameraYawRad(m, turretDeg);
        double[] c = rotate(m.camFwd, m.camLeft, a);
        return new double[]{m.axisFwd + c[0], m.axisLeft + c[1]};
    }

    /**
     * Where the sighted point is relative to the robot (tracking centre), in the ROBOT frame.
     *
     * @return {fwd, left, height above the tiles}
     */
    public static double[] targetInRobot(Mount m, double sx, double sy, double sz, double turretDeg) {
        double[] b = sensorToBody(sx, sy, sz, m.rollDeg);
        double[] lv = bodyToLevel(b[0], b[1], b[2], m.tiltDeg);
        double[] rel = rotate(lv[0], lv[1], cameraYawRad(m, turretDeg));
        double[] lens = lensInRobot(m, turretDeg);
        return new double[]{lens[0] + rel[0], lens[1] + rel[1], m.camHeight + lv[2]};
    }

    /**
     * Robot position (tracking centre, field frame) that sees a CELL at (cellX, cellY) this way.
     *
     * @return {x, y, height of the sighted point above the tiles}
     */
    public static double[] robotFromSighting(Mount m, double sx, double sy, double sz, double turretDeg,
                                             double headingRad, double cellX, double cellY) {
        double[] t = targetInRobot(m, sx, sy, sz, turretDeg);
        double[] f = rotate(t[0], t[1], headingRad);
        return new double[]{cellX - f[0], cellY - f[1], t[2]};
    }

    /** the forward model (tests, simulation): what the SDK would report for a point at (px, py, pz) */
    public static double[] expectedSensor(Mount m, double robotX, double robotY, double headingRad, double turretDeg,
                                          double px, double py, double pz) {
        double[] rel = rotate(px - robotX, py - robotY, -headingRad);
        double[] lens = lensInRobot(m, turretDeg);
        double[] cam = rotate(rel[0] - lens[0], rel[1] - lens[1], -cameraYawRad(m, turretDeg));
        double[] b = levelToBody(cam[0], cam[1], pz - m.camHeight, m.tiltDeg);
        return bodyToSensor(b[0], b[1], b[2], m.rollDeg);
    }

    /** horizontal distance lens -> sighted point */
    public static double floorRange(Mount m, double sx, double sy, double sz) {
        double[] b = sensorToBody(sx, sy, sz, m.rollDeg);
        double[] lv = bodyToLevel(b[0], b[1], b[2], m.tiltDeg);
        return Math.hypot(lv[0], lv[1]);
    }

    /** bearing from the lens axis (deg, left = +), after undoing the roll and tilt */
    public static double bearingDeg(Mount m, double sx, double sy, double sz) {
        double[] b = sensorToBody(sx, sy, sz, m.rollDeg);
        double[] lv = bodyToLevel(b[0], b[1], b[2], m.tiltDeg);
        return Math.toDegrees(Math.atan2(lv[1], lv[0]));
    }

    public static double[] rotate(double x, double y, double a) {
        double c = Math.cos(a), s = Math.sin(a);
        return new double[]{x * c - y * s, x * s + y * c};
    }
}
