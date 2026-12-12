package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * The turret zero survives from one OpMode to the next (review 1 Dec: AUTO's zero must reach the TeleOp - nobody may
 * touch the robot between them). The turret encoder is NOT reset at INIT any more (LR1Hardware); this remembers, for
 * the life of the Robot Controller app (= one power cycle), that the encoder was zeroed on the mark and the last
 * encoder reading seen. A new OpMode carries the zero only if the encoder still reads within {@link #TOL_DEG} of that
 * last reading (an encoder / hub reset or a turret turned while unpowered breaks the chain -> not zeroed).
 * Pure Java, static on purpose (one per app process).
 */
public final class TurretZeroMemory {
    private TurretZeroMemory() {
    }

    /** review 2: 5 deg (a turret that settles after the last loop reading must not lose the zero) */
    public static final double TOL_DEG = 5.0;

    private static boolean valid = false;
    private static double lastTicks = Double.NaN, lastCarryDiffDeg = Double.NaN;

    /** the encoder was just reset on the alignment mark */
    public static synchronized void zeroed() {
        valid = true;
        lastTicks = 0;
    }

    /** the last encoder reading of a zeroed turret (call every loop) */
    public static synchronized void remember(double ticks) {
        if (valid && Double.isFinite(ticks)) {
            lastTicks = ticks;
        }
    }

    /** the zero can no longer be trusted (fault, encoder jump, re-zero started) */
    public static synchronized void invalidate() {
        valid = false;
        lastTicks = Double.NaN;
    }

    /** a new OpMode starts: may it keep the zero? (invalidates it if not) */
    public static synchronized boolean carryOver(double ticksNow) {
        lastCarryDiffDeg = Double.isFinite(ticksNow) && Double.isFinite(lastTicks)
                ? (ticksNow - lastTicks) / TurretMath.TICKS_PER_DEG : Double.NaN;
        boolean ok = valid && Double.isFinite(ticksNow) && Double.isFinite(lastTicks)
                && Math.abs(ticksNow - lastTicks) <= TOL_DEG * TurretMath.TICKS_PER_DEG;
        if (!ok) {
            invalidate();
        }
        return ok;
    }

    /**
     * Review 13 Dec: would a new OpMode carry the zero with the encoder reading {@code ticksNow}? The SAME rule as
     * {@link #carryOver}, but nothing changes - an INIT screen can check it every loop (a bump after AUTO shows at once,
     * while the crew can still re-zero).
     */
    public static synchronized boolean wouldCarry(double ticksNow) {
        return valid && Double.isFinite(ticksNow) && Double.isFinite(lastTicks)
                && Math.abs(ticksNow - lastTicks) <= TOL_DEG * TurretMath.TICKS_PER_DEG;
    }

    /** encoder now minus the remembered reading at the last carry-over check (deg; NaN = nothing remembered) */
    public static synchronized double lastCarryDiffDeg() {
        return lastCarryDiffDeg;
    }

    public static synchronized boolean valid() {
        return valid;
    }
}
