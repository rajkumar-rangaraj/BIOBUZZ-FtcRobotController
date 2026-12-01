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

    private static boolean valid = false;
    private static String source = "not set in this power cycle";

    public static synchronized void markValid(String why) {
        valid = true;
        source = why;
    }

    public static synchronized void invalidate(String why) {
        valid = false;
        source = why;
    }

    public static synchronized boolean valid() {
        return valid;
    }

    public static synchronized String source() {
        return source;
    }
}
