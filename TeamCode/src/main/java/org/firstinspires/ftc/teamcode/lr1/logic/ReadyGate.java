package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * shooterReady: the measured speed within +-(TOL x target + ABS) of the target for HOLD s in a row (SHOT_SIM: 1 % for
 * 0.20 s; SOFTWARE_PLAN: 1.5 % for 60 ms; sim 1 Dec: + one encoder count, {@link #tolAbs}). A NaN / infinite reading
 * or target is never ready (and restarts the hold). Pure Java.
 */
public class ReadyGate {
    public double tolFrac = 0.01;
    /** absolute tolerance in the measured unit (Shooter: one encoder count per second = 60 / 28 RPM) */
    public double tolAbs = 0.0;
    public double holdS = 0.20;

    private double inSince = Double.NaN;

    public boolean update(double t, double measured, double target) {
        if (!inBand(measured, target, tolFrac, tolAbs)) {
            inSince = Double.NaN;
            return false;
        }
        if (Double.isNaN(inSince)) {
            inSince = t;
        }
        return t - inSince >= holdS;
    }

    public void reset() {
        inSince = Double.NaN;
    }

    /** this ONE sample is inside the band (finite, target > 0) */
    public static boolean inBand(double measured, double target, double tolFrac, double tolAbs) {
        return Double.isFinite(measured) && Double.isFinite(target) && target > 0
                && Math.abs(measured - target) <= tolFrac * target + tolAbs;
    }

    /** the LR1 shooter band (LR1Config.SHOOTER_READY_TOL + SHOOTER_READY_TOL_ABS_RPM) for this sample */
    public static boolean shooterInBand(double rpm, double targetRpm) {
        return inBand(rpm, targetRpm, org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.SHOOTER_READY_TOL,
                org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.SHOOTER_READY_TOL_ABS_RPM);
    }
}
