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
}
