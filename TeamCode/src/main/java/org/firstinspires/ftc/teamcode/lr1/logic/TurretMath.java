package org.firstinspires.ftc.teamcode.lr1.logic;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

/**
 * Turret angle math and the v13 software limits (SOFTWARE_PLAN "Turret limits, speeds and homing"). Pure Java.
 *
 * Angle: degrees, 0 = shooter forward, + = the direction + power turns it (CCW from above - CHECK on the robot),
 * 180 = straight back = the alignment mark where the encoder is zeroed. Range 10 .. 350 deg, never past it:
 * nothing mechanical stops the turret any more.
 */
public final class TurretMath {
    private TurretMath() {
    }

    public static final double TICKS_PER_DEG = LR1Config.TURRET_TICKS_PER_DEG;
    public static final double MIN_DEG = LR1Config.TURRET_MIN_DEG;
    public static final double MAX_DEG = LR1Config.TURRET_MAX_DEG;
    public static final double MARK_DEG = LR1Config.TURRET_MARK_DEG;

    /** encoder ticks (zeroed on the alignment mark) -> turret angle */
    public static double ticksToDeg(double ticks) {
        return MARK_DEG + ticks / TICKS_PER_DEG;
    }

    public static double degToTicks(double deg) {
        return (deg - MARK_DEG) * TICKS_PER_DEG;
    }

    /** 0 .. 360 */
    public static double wrap360(double deg) {
        double d = deg % 360.0;
        return d < 0 ? d + 360.0 : d;
    }

    /** -180 .. 180 */
    public static double wrap180(double deg) {
        double d = wrap360(deg);
        return d > 180.0 ? d - 360.0 : d;
    }

    public static double clampToSoftLimits(double deg) {
        return Math.max(MIN_DEG, Math.min(MAX_DEG, deg));
    }

    public static boolean withinSoftLimits(double deg) {
        return deg >= MIN_DEG && deg <= MAX_DEG;
    }

    /**
     * Any wanted direction (e.g. from a field bearing, any multiple of 360) -> the one legal turret angle. The range is
     * a single 340 deg arc that does not contain 0, so there is exactly one representation in 0 .. 360; inside the
     * 20 deg dead zone around forward the nearer soft limit is used.
     */
    public static double legalTarget(double wantedDeg) {
        double w = wrap360(wantedDeg);
        if (withinSoftLimits(w)) {
            return w;
        }
        return w < 180.0 ? MIN_DEG : MAX_DEG;
    }

    public static boolean inSlowZone(double deg) {
        return deg < MIN_DEG + LR1Config.TURRET_SLOW_ZONE_DEG || deg > MAX_DEG - LR1Config.TURRET_SLOW_ZONE_DEG;
    }

    /** the indexer may move a ball into the turret only with the turret around the rear (SOFTWARE_PLAN LOAD RANGE) */
    public static boolean inLoadRange(double deg) {
        return deg >= LR1Config.TURRET_LOAD_MIN_DEG && deg <= LR1Config.TURRET_LOAD_MAX_DEG;
    }

    /**
     * The only way a power reaches the turret motor: |power| <= 0.35; in the slow zone <= 0.15; never outward at or
     * past a soft limit. Speed cap ({@link #speedCapDegS}): while the turret already turns the way the power pushes
     * and is faster than the cap there, the power is 0 (BRAKE slows it; it pushes again once below the cap); a power
     * against the motion (braking) is never reduced. The overshoot this gives is NOT proven by the unit tests:
     * TEST_PLAN T4 must measure it on the robot.
     *
     * @param deg      measured angle
     * @param power    wanted power (+ = angle up)
     * @param velDegS  measured angular speed (deg/s, NaN = unknown)
     */
    public static double limitPower(double deg, double power, double velDegS) {
        if (Double.isNaN(deg) || Double.isNaN(power)) {
            return 0;
        }
        boolean slow = inSlowZone(deg);
        double cap = slow ? LR1Config.TURRET_SLOW_POWER : LR1Config.TURRET_POWER_CAP;
        double p = Math.max(-cap, Math.min(cap, power));
        if ((deg >= MAX_DEG && p > 0) || (deg <= MIN_DEG && p < 0)) {
            return 0;
        }
        if (!Double.isNaN(velDegS) && p != 0 && Math.signum(velDegS) == Math.signum(p)
                && Math.abs(velDegS) > speedCapDegS(deg, Math.signum(p))) {
            return 0;
        }
        return p;
    }

    /**
     * Allowed speed (deg/s) at an angle when moving in {@code dir} (+1 = angle up): 90 in the slow zone, 300 in the
     * middle; moving TOWARD a limit it ramps from 90 at the slow-zone edge to 300 TURRET_APPROACH_DEG further out, so
     * the turret is already slow when it enters the slow zone.
     */
    public static double speedCapDegS(double deg, double dir) {
        double slowCap = LR1Config.TURRET_SLOW_SPEED_DEG_S, fullCap = LR1Config.TURRET_SPEED_CAP_DEG_S;
        if (inSlowZone(deg)) {
            return slowCap;
        }
        double toLimit = dir > 0 ? MAX_DEG - deg : deg - MIN_DEG;
        double beyondSlow = toLimit - LR1Config.TURRET_SLOW_ZONE_DEG;
        if (beyondSlow >= LR1Config.TURRET_APPROACH_DEG) {
            return fullCap;
        }
        return slowCap + (fullCap - slowCap) * Math.max(0.0, beyondSlow) / LR1Config.TURRET_APPROACH_DEG;
    }

    /**
     * P seek toward a (legalised) target with a deadband and a friction floor: |error| < TURRET_DEADBAND_DEG -> 0,
     * else at least TURRET_MIN_POWER (a healthy turret always moves, so the encoder watchdog never sees a powered
     * turret held by friction). The result still goes through {@link #limitPower}.
     */
    public static double seekPower(double deg, double targetDeg, double kPPerDeg) {
        return minPowerP(legalTarget(targetDeg) - deg, kPPerDeg, Double.POSITIVE_INFINITY);
    }

    /** deadband + friction floor + ceiling: 0 inside the deadband, else sign(err) x clamp(|err| x kP, min, maxPower) */
    public static double minPowerP(double errDeg, double kPPerDeg, double maxPower) {
        if (Double.isNaN(errDeg) || Math.abs(errDeg) < LR1Config.TURRET_DEADBAND_DEG) {
            return 0;
        }
        double mag = Math.min(maxPower, Math.max(LR1Config.TURRET_MIN_POWER, Math.abs(errDeg) * kPPerDeg));
        return Math.signum(errDeg) * mag;
    }

    /**
     * Turret angle that points the shooter at a field point. Field frame: x, y in any length unit, heading in radians
     * CCW from +x (Pedro / Pinpoint convention). Returns the raw angle (0 .. 360), not yet legalised.
     */
    public static double aimDeg(double robotX, double robotY, double robotHeadingRad, double targetX, double targetY) {
        double bearing = Math.toDegrees(Math.atan2(targetY - robotY, targetX - robotX) - robotHeadingRad);
        return wrap360(bearing);
    }
}
