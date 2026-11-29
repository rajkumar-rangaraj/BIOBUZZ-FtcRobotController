package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * May the robot shoot right now? (AUTO; later TeleOp.) Every device of the feed path must be configured, the turret
 * zeroed on the alignment mark, and no turret / shooter / indexer fault latched. Pure Java.
 */
public final class ShootInterlock {
    private ShootInterlock() {
    }

    /**
     * @param turretFault   null = no fault, else the reason (same for the others)
     * @return null = may shoot; else why not (for the driver screen)
     */
    public static String reason(boolean blocker, boolean kicker, boolean indexer, boolean shooter, boolean turret,
                                boolean turretZeroed, String turretFault, String shooterFault, String indexerFault) {
        StringBuilder missing = new StringBuilder();
        String[] names = {"blocker", "kicker", "indexer", "shooter", "turret"};
        boolean[] present = {blocker, kicker, indexer, shooter, turret};
        for (int i = 0; i < names.length; i++) {
            if (!present[i]) {
                missing.append(missing.length() == 0 ? "" : ", ").append(names[i]);
            }
        }
        if (missing.length() > 0) {
            return "NO SHOOTING: not configured: " + missing;
        }
        if (!turretZeroed) {
            return "NO SHOOTING: turret not zeroed (turn it onto the mark, X in INIT)";
        }
        if (turretFault != null) {
            return "NO SHOOTING: " + turretFault;
        }
        if (shooterFault != null) {
            return "NO SHOOTING: " + shooterFault;
        }
        if (indexerFault != null) {
            return "NO SHOOTING: " + indexerFault;
        }
        return null;
    }

    /** follower started, Pinpoint READY, finite pose: null = healthy (checked every AUTO loop, see AutoFlow) */
    public static String localizationHealth(boolean followerPresent, boolean pinpointReady, boolean poseFinite) {
        if (!followerPresent) {
            return "NO SHOOTING: no localization (Pedro follower did not start)";
        }
        if (!pinpointReady) {
            return "NO SHOOTING: Pinpoint missing or not READY - pose unknown";
        }
        if (!poseFinite) {
            return "NO SHOOTING: pose is not a number (localizer fault)";
        }
        return null;
    }

    /**
     * Localization health for AUTO shooting (aim and shot distance come from the pose).
     *
     * @param followerPresent  Pedro follower created
     * @param pinpointReady    Pinpoint configured and its device status READY
     * @param poseFinite       x, y, heading of the follower pose are all finite numbers
     * @param driving          Pedro tuned and allowed to drive
     * @param movedFromStartIn distance of the pose from the known start pose (only judged while NOT driving)
     * @param startTolIn       allowed distance from the start pose while not driving
     * @return null = pose usable; else why not
     */
    public static String localizationReason(boolean followerPresent, boolean pinpointReady, boolean poseFinite,
                                            boolean driving, double movedFromStartIn, double startTolIn) {
        String health = localizationHealth(followerPresent, pinpointReady, poseFinite);
        if (health != null) {
            return health;
        }
        if (!driving && !(movedFromStartIn <= startTolIn)) {
            return String.format(java.util.Locale.US, "NO SHOOTING: Pedro not tuned and the robot is %.1f in from the "
                    + "start pose (pushed?) - aim / distance unknown", movedFromStartIn);
        }
        return null;
    }
}
