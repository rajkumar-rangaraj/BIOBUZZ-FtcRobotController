package org.firstinspires.ftc.teamcode.lr1.logic;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

/**
 * Turret angle math and the software limits (SOFTWARE_PLAN "Turret limits, speeds and homing"). Pure Java.
 *
 * Angle: SIGNED degrees, 0 = shooter straight over the INTAKE (robot front), + = the direction + power turns it (CCW
 * from above - CHECK on the robot), +-180 = straight back. 13 Dec (coach): HOME = FRONT - the alignment mark where the
 * encoder is zeroed is {@link #MARK_DEG} (0) and the range is {@link #CENTER_DEG} +- LR1Config.TURRET_HALF_RANGE_DEG
 * (-90 .. +90 now, the ONE constant to widen to +-180 later). The angle from the encoder is continuous (never wrapped):
 * a turret past a limit reads past it and the guard sees it. Every wanted DIRECTION is first put into the turret's own
 * window {@link #toRange} ([CENTER - 180, CENTER + 180)), then clamped to the nearer soft limit. Nothing mechanical
 * stops the turret.
 */
public final class TurretMath {
    private TurretMath() {
    }

    public static final double TICKS_PER_DEG = LR1Config.TURRET_TICKS_PER_DEG;
    public static final double MIN_DEG = LR1Config.TURRET_MIN_DEG;
    public static final double MAX_DEG = LR1Config.TURRET_MAX_DEG;
    public static final double MARK_DEG = LR1Config.TURRET_MARK_DEG;
    public static final double CENTER_DEG = LR1Config.TURRET_CENTER_DEG;

    /** encoder ticks (zeroed on the alignment mark) -> turret angle (continuous, not wrapped) */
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

    /** any direction (any multiple of 360) -> the same direction in the turret's window [CENTER - 180, CENTER + 180) */
    public static double toRange(double deg) {
        return CENTER_DEG - 180.0 + wrap360(deg - CENTER_DEG + 180.0);
    }

    public static double clampToSoftLimits(double deg) {
        return Math.max(MIN_DEG, Math.min(MAX_DEG, deg));
    }

    public static boolean withinSoftLimits(double deg) {
        return deg >= MIN_DEG && deg <= MAX_DEG;
    }

    /**
     * Any wanted direction (e.g. from a field bearing, any multiple of 360) -> the one legal turret angle: its
     * representation in {@link #toRange} if that is inside the soft limits, else the nearer soft limit (the side of
     * the centre it is on). Works for a range through 0 (-90 .. 90) as well as the old 10 .. 350 around the rear.
     */
    public static double legalTarget(double wantedDeg) {
        double w = toRange(wantedDeg);
        if (withinSoftLimits(w)) {
            return w;
        }
        return w < CENTER_DEG ? MIN_DEG : MAX_DEG;
    }

    /**
     * Review 13 Dec: an AIM DIRECTION (wrapped) -> a legal POSITION, chosen from the turret's CURRENT angle: the
     * representation nearest to it (never a near-full turn to reach the same direction, e.g. +180 vs -180 when the
     * range is +-180), else the other representation if only that one is legal (the turret must unwind - it can not
     * cross the cable limit), else the soft limit on the side it is wanted. NaN current = {@link #legalTarget}.
     */
    public static double legalAim(double wantedDeg, double currentDeg) {
        return legalAim(wantedDeg, currentDeg, MIN_DEG, MAX_DEG);
    }

    /** {@link #legalAim(double, double)} for any soft limits (tests: the later +-180 range) */
    public static double legalAim(double wantedDeg, double currentDeg, double minDeg, double maxDeg) {
        if (Double.isNaN(wantedDeg)) {
            return Double.NaN;
        }
        if (!Double.isFinite(currentDeg)) {
            double w = toRange(wantedDeg);
            return w >= minDeg && w <= maxDeg ? w : w < CENTER_DEG ? minDeg : maxDeg;
        }
        double near = currentDeg + wrap180(wantedDeg - currentDeg);
        if (near >= minDeg && near <= maxDeg) {
            return near;
        }
        double other = near - Math.signum(near - (minDeg + maxDeg) / 2) * 360.0;
        if (other >= minDeg && other <= maxDeg) {
            return other;
        }
        return Math.max(minDeg, Math.min(maxDeg, near));
    }

    /** "-90..+90" - the soft limits for the driver screens */
    public static String rangeText() {
        return String.format(java.util.Locale.US, "%+.0f..%+.0f", MIN_DEG, MAX_DEG);
    }
    public static boolean inSlowZone(double deg) {
        return deg < MIN_DEG + LR1Config.TURRET_SLOW_ZONE_DEG || deg > MAX_DEG - LR1Config.TURRET_SLOW_ZONE_DEG;
    }

    /**
     * The indexer may move a ball into the turret only with the turret inside the LOAD RANGE (SOFTWARE_PLAN LOAD
     * RANGE; the hand-off geometry, LR1Config.TURRET_LOAD_CENTER_DEG: the front since 13 Dec): within TURRET_LOAD_HALF_DEG of the load
     * centre, any representation of the angle.
     */
    public static boolean inLoadRange(double deg) {
        return inLoadRange(deg, LR1Config.TURRET_LOAD_CENTER_DEG, LR1Config.TURRET_LOAD_HALF_DEG);
    }

    /** {@link #inLoadRange(double)} for a given load range (TeleOpConfig.loadCenterDeg / loadHalfDeg) */
    public static boolean inLoadRange(double deg, double centerDeg, double halfDeg) {
        return Math.abs(wrap180(deg - centerDeg)) <= halfDeg;
    }

    /**
     * A turret target moved into the LOAD RANGE shrunk by {@code marginDeg} at each end (unchanged when already
     * inside; NaN stays NaN), then legalised: the nearest load-range edge, clamped to the soft limits.
     */
    public static double clampIntoLoadRange(double targetDeg, double marginDeg) {
        return clampIntoLoadRange(targetDeg, marginDeg, LR1Config.TURRET_LOAD_CENTER_DEG,
                LR1Config.TURRET_LOAD_HALF_DEG);
    }

    public static double clampIntoLoadRange(double targetDeg, double marginDeg, double centerDeg, double halfDeg) {
        if (!Double.isFinite(targetDeg)) {
            return targetDeg;
        }
        double half = Math.max(0, halfDeg - marginDeg);
        double d = wrap180(targetDeg - centerDeg);
        if (Math.abs(d) <= half) {
            return targetDeg;
        }
        return legalTarget(centerDeg + Math.signum(d) * half);
    }

    /** "90..270" style text of the LOAD RANGE for the driver screens */
    public static String loadRangeText() {
        return loadRangeText(LR1Config.TURRET_LOAD_CENTER_DEG, LR1Config.TURRET_LOAD_HALF_DEG);
    }

    public static String loadRangeText(double centerDeg, double halfDeg) {
        return String.format(java.util.Locale.US, "%.0f..%.0f", centerDeg - halfDeg, centerDeg + halfDeg);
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
     * P seek toward a mechanical POSITION target (review 13 Dec: clamped to the soft limits, NEVER wrapped - an aim
     * direction goes through {@link #legalAim} first) with a deadband and a friction floor: |error| <
     * TURRET_DEADBAND_DEG -> 0, else at least TURRET_MIN_POWER (a healthy turret always moves, so the encoder
     * watchdog never sees a powered turret held by friction). The result still goes through {@link #limitPower}.
     */
    public static double seekPower(double deg, double targetDeg, double kPPerDeg) {
        return minPowerP(clampToSoftLimits(targetDeg) - deg, kPPerDeg, Double.POSITIVE_INFINITY);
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
     * CCW from +x (Pedro / Pinpoint convention). Returns the raw direction in the turret's window ({@link #toRange}:
     * [-180, 180) with HOME = FRONT), not yet legalised.
     */
    public static double aimDeg(double robotX, double robotY, double robotHeadingRad, double targetX, double targetY) {
        double bearing = Math.toDegrees(Math.atan2(targetY - robotY, targetX - robotX) - robotHeadingRad);
        return toRange(bearing);
    }
}
