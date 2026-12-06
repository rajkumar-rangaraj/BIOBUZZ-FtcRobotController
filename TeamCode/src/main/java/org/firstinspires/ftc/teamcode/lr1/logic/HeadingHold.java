package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * 5 Dec (team: the robot curves right - the right drivetrain drags more under load): HEADING HOLD for the TeleOps.
 * While the driver translates (left stick) without turning (right stick in its deadband), the heading at that moment
 * is locked and a small turn command holds it (heading CCW +:  LR1Hardware.gyroHeadingRad - the Control Hub gyro;
  * the drive encoders saw only half the real turn because the wheels slip while speeding up). Touching the turn stick releases it at once;
 * after a turn it waits {@link #settleS} so the robot's own rotation stops before the new heading is locked.
 * Safety: an error that grows past {@link #faultRad} (a wrong heading sign would run away) turns the hold OFF until
 * {@link #reset()}. Returns the turn-stick value to use (same convention as gamepad right_stick_x: + = clockwise).
 * Pure Java (HeadingHoldTest).
 */
public class HeadingHold {
    public double kP = 1.2;                          // stick units per rad of error (~0.02 per deg)
    public double maxTurn = 0.35;
    public double settleS = 0.25;
    public double faultRad = Math.toRadians(30);
    public boolean enabled = true;

    private double target = Double.NaN, releasedT = Double.NaN;
    private boolean faulted = false;

    private static double wrap(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    /**
     * @param headingRad robot heading (CCW +); NaN = no hold
     * @param rx         driver's turn stick (right_stick_x, + = clockwise)
     * @param moving     the driver is translating (left stick outside its deadband)
     */
    public double update(double t, double headingRad, double rx, boolean moving, double deadband) {
        if (!enabled || faulted || !Double.isFinite(headingRad)) {
            target = Double.NaN;
            return rx;
        }
        if (Math.abs(rx) > deadband) {
            target = Double.NaN;
            releasedT = t;
            return rx;
        }
        if (!moving) {
            target = Double.NaN;
            return rx;
        }
        if (Double.isNaN(target)) {
            if (!Double.isNaN(releasedT) && t - releasedT < settleS) {
                return rx;
            }
            target = headingRad;
        }
        double err = wrap(target - headingRad);
        if (Math.abs(err) > faultRad) {
            faulted = true;
            target = Double.NaN;
            return rx;
        }
        return Math.max(-maxTurn, Math.min(maxTurn, -kP * err));
    }

    public boolean holding() {
        return !Double.isNaN(target);
    }

    public boolean faulted() {
        return faulted;
    }

    public void reset() {
        faulted = false;
        target = Double.NaN;
        releasedT = Double.NaN;
    }

    public String status() {
        return !enabled ? "OFF" : faulted ? "FAULT (heading ran away - off)" : holding() ? "holding" : "ready";
    }
}
