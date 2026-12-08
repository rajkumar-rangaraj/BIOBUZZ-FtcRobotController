package org.firstinspires.ftc.teamcode.lr1.localization;

/**
 * Is the localizer's pose a real field pose in this power cycle? (review 1 Dec) The Pinpoint keeps whatever pose it
 * has across OpModes - after a power cycle that is (0, 0, 0), which is a perfectly "healthy" but WRONG pose. The
 * TeleOp therefore treats the pose as unhealthy until either the drive team confirmed the start mark in INIT (A), the
 * pose was reset on the start mark (L3 + R3), or an LR1 AUTO of this power cycle set the start pose and ended without a
 * localization fault. Static on purpose (one per app process). Pure Java.
 */
public final class PoseSession {
    private PoseSession() {
    }

    private static boolean valid = false, fromAuto = false;
    private static String source = "not set in this power cycle";

    public static synchronized void markValid(String why) {
        valid = true;
        fromAuto = false;
        source = why;
    }

    /** an LR1 AUTO ended normally with a healthy pose: the TeleOp keeps it (INIT A is refused, bug bash BB01 F2) */
    public static synchronized void markValidFromAuto(String why) {
        valid = true;
        fromAuto = true;
        source = why;
    }

    public static synchronized void invalidate(String why) {
        valid = false;
        fromAuto = false;
        source = why;
    }

    /**
     * A TeleOp started (PLAY) on the AUTO carry: it is now the TeleOp's pose. Stays valid, but a later TeleOp of the
     * same power cycle no longer refuses INIT HOLD A for it (the pose may be stale by then).
     */
    public static synchronized void consumeAutoCarry() {
        fromAuto = false;
    }

    /** the valid pose was carried from an LR1 AUTO */
    public static synchronized boolean fromAuto() {
        return fromAuto;
    }

    /**
     * TeleOp INIT HOLD A (start-mark recalibration): why it is refused now (null = allowed). A healthy pose carried
     * from AUTO must not be overwritten - the robot is no longer on the start mark after AUTO.
     *
     * @param localizerHealthy the localizer reports a healthy pose now
     */
    public static synchronized String initStartMarkRefusal(boolean localizerHealthy) {
        return valid && fromAuto && localizerHealthy
                ? "A refused: the pose was carried HEALTHY from AUTO - keep it (the robot is not on the start mark)"
                : null;
    }

    public static synchronized boolean valid() {
        return valid;
    }

    public static synchronized String source() {
        return source;
    }
}
