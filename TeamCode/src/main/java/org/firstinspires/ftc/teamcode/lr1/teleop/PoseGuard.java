package org.firstinspires.ftc.teamcode.lr1.teleop;

/**
 * Plausibility filter for raw odometry poses (pure Java, unit tested). A sample that moved farther than the robot
 * can ({@link #maxSpeedInPerS} x dt + {@link #marginIn}) is a glitch (bad I2C read): it is rejected and the last good
 * pose is kept. {@link #latchAfter} glitches IN A ROW (the device really jumped somewhere else) latch "unhealthy"
 * until {@link #reset}: the pose can no longer be trusted until the driver resets it on the start mark.
 */
public class PoseGuard {
    public double maxSpeedInPerS = 90.0;     // LR1 on 435 RPM 104 mm wheels: ~78 in/s free
    public double marginIn = 4.0;
    public double maxTurnRadPerS = Math.toRadians(720);
    public int latchAfter = 3;

    private double lastT = Double.NaN, x = Double.NaN, y = Double.NaN, h = Double.NaN;
    private int inARow = 0, glitches = 0;
    private boolean latched = false;

    /** @return true = the sample was accepted (x / y / h now hold it) */
    public boolean accept(double t, double sx, double sy, double sh) {
        if (!Double.isFinite(sx) || !Double.isFinite(sy) || !Double.isFinite(sh)) {
            return glitch();
        }
        if (!Double.isNaN(lastT)) {
            double dt = Math.max(0.0, t - lastT);
            double move = Math.hypot(sx - x, sy - y);
            double turn = Math.abs(org.firstinspires.ftc.teamcode.lr1.logic.PoseMath.wrapPi(sh - h));
            if (move > maxSpeedInPerS * dt + marginIn || turn > maxTurnRadPerS * dt + Math.toRadians(20)) {
                return glitch();
            }
        }
        lastT = t;
        x = sx;
        y = sy;
        h = sh;
        inARow = 0;
        return true;
    }

    private boolean glitch() {
        glitches++;
        if (++inARow >= latchAfter) {
            latched = true;
        }
        return false;
    }

    /** the pose was set on purpose (start mark / heading reset): trust it from here */
    public void reset(double t, double sx, double sy, double sh) {
        lastT = t;
        x = sx;
        y = sy;
        h = sh;
        inARow = 0;
        latched = false;
    }

    public boolean latched() {
        return latched;
    }

    public int glitches() {
        return glitches;
    }

    public double x() {
        return x;
    }

    public double y() {
        return y;
    }

    public double h() {
        return h;
    }
}
