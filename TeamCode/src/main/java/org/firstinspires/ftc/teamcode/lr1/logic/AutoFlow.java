package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * AUTO step flow decisions that must not depend on the step the robot is in (pure Java, unit tested).
 * Localization health is checked EVERY loop in every active step: a loss that lasts {@link LocalizationWatch#debounceS}
 * is latched and moves SPIN_UP / SHOOT / PARK to LOCALIZATION_FAULT, where the follower is stopped, the drive motors
 * get 0, the feed stops and the blocker closes on stillness - the robot never drives (or parks) blind.
 */
public final class AutoFlow {
    private AutoFlow() {
    }

    public enum Step { SPIN_UP, SHOOT, PARK, LOCALIZATION_FAULT, DONE }

    /** debounced (a single bad read is not a loss), then latched until the OpMode ends */
    public static class LocalizationWatch {
        public double debounceS = 0.10;
        private double badSince = Double.NaN;
        private String latched = null;

        /**
         * @param healthReason null = localization healthy this loop, else why not
         * @return null = OK; else the latched reason
         */
        public String update(double t, String healthReason) {
            if (latched != null) {
                return latched;
            }
            if (healthReason == null) {
                badSince = Double.NaN;
                return null;
            }
            if (Double.isNaN(badSince)) {
                badSince = t;
            }
            if (t - badSince >= debounceS) {
                latched = healthReason;
            }
            return latched;
        }
    }

    /** the next step after the localization check: any active step -> LOCALIZATION_FAULT on a latched loss */
    public static Step onLocalization(Step step, String latchedReason) {
        if (latchedReason == null || step == Step.DONE || step == Step.LOCALIZATION_FAULT) {
            return step;
        }
        return Step.LOCALIZATION_FAULT;
    }

    /**
     * The drivetrain may follow a path only while parking, with tuned Pedro AND a localization that is healthy in THIS
     * loop (not just "not latched yet": during the debounce the robot holds still).
     */
    public static boolean mayDrive(Step step, boolean pedroTuned, boolean healthyNow) {
        return pedroTuned && healthyNow && step == Step.PARK;
    }

    /**
     * true = localization is unhealthy this loop but not (yet) latched: stay in the current step, no step change,
     * no feeding, no driving - wait for recovery or for the latch to move to LOCALIZATION_FAULT.
     */
    public static boolean waitForLocalization(String healthNow, String latched) {
        return healthNow != null && latched == null;
    }
}
