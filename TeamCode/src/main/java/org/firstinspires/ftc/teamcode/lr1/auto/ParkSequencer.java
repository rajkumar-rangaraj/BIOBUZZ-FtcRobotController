package org.firstinspires.ftc.teamcode.lr1.auto;

import org.firstinspires.ftc.teamcode.auto.AutoField;

import java.util.List;

/**
 * Step machine of the parking AUTOs (pure Java, unit tested). {@link #update} returns the pose of a leg to START
 * following this loop (null = nothing new); the OpMode follows it with Pedro.
 * <ul>
 *   <li>PARK_ONLY: WAIT (until the wait time) -> OFF_WALL (leg 0) -> DRIVE (legs to the slot) -> DONE.</li>
 *   <li>LEAVE_BALLS: OFF_WALL at once -> WAIT (until the wait time, counted from the AUTO start) -> DRIVE -> DONE.</li>
 *   <li>OFF_WALL = leg 0, straight off the start wall: 13 Dec FORWARD for the PARK AUTOs, still backwards for the
 *       FLOWER AUTO's unchanged start.</li>
 * </ul>
 * Localization unhealthy this loop: the leg is dropped (the OpMode stops driving) and restarted from the real pose once
 * healthy. A latched loss = FAULT: never drives again. 8 Dec bug bash (BB05 #3/#4): a leg that is still busy after
 * {@link #LEG_TIMEOUT_S} (e.g. pushed against another robot) or a robot more than {@link #CORRIDOR_IN} off its leg's
 * line = FAULT (stop; it never skips ahead - the next leg from there could cut across the partner's slot), and at
 * {@link #DRIVE_CUT_S} on the AUTO clock the drive is cut (FAULT) wherever it is.
 */
public final class ParkSequencer {
    public enum Step { WAIT, OFF_WALL, DRIVE, DONE, FAULT }

    public static final double LEG_TIMEOUT_S = 6.0;
    /** off the line from the leg's start to its end by more than this (in) = FAULT */
    public static final double CORRIDOR_IN = 8.0;
    /** the drive is cut here (s on the AUTO's own clock: margin to the field's 30 s) */
    public static final double DRIVE_CUT_S = 28.0;
    /** Pedro needs a moment to report busy after follow() */
    public static final double BUSY_GRACE_S = 0.3;

    private final List<AutoField.Pose> legs;
    private final ParkPlan.Mode mode;
    private final double waitS;
    private Step step;
    private int leg = 0;
    private boolean legActive = false;
    private boolean backedOff = false;
    private double legT = 0;
    private final AutoField.Pose start;
    private String fault = null;

    public ParkSequencer(List<AutoField.Pose> legs, ParkPlan.Mode mode, double waitS) {
        this(legs, mode, waitS, null);
    }

    /** @param start the start pose (the first leg's line begins here; null = no corridor check) */
    public ParkSequencer(List<AutoField.Pose> legs, ParkPlan.Mode mode, double waitS, AutoField.Pose start) {
        this.start = start;
        this.legs = legs;
        this.mode = mode;
        this.waitS = ParkPlan.clampWait(waitS);
        step = mode == ParkPlan.Mode.LEAVE_BALLS || this.waitS <= 0 ? Step.OFF_WALL : Step.WAIT;
    }

    /**
     * @param t            seconds since the AUTO start
     * @param healthyNow   localization healthy this loop
     * @param latchedFault non-null = latched localization loss
     * @param busy         Pedro is following a path
     * @return the leg pose to start following now, or null
     */
    public AutoField.Pose update(double t, boolean healthyNow, String latchedFault, boolean busy) {
        return update(t, healthyNow, latchedFault, busy, null);
    }

    /** @param here the robot pose now (null = unknown: no corridor check this loop) */
    public AutoField.Pose update(double t, boolean healthyNow, String latchedFault, boolean busy, AutoField.Pose here) {
        if (step == Step.DONE || step == Step.FAULT) {
            return null;
        }
        if (latchedFault != null) {
            return fault("localization lost: " + latchedFault);
        }
        if (t >= DRIVE_CUT_S) {
            return fault(String.format(java.util.Locale.US, "%.0f s: drive cut (end of AUTO)", DRIVE_CUT_S));
        }
        if (!healthyNow) {
            legActive = false;          // restart this leg from the real pose once healthy
            return null;
        }
        // review: also while it waits after leaving the wall (pushed there?) - before the WAIT returns
        if (here != null && (legActive || backedOff) && offCorridor(here)) {
            return offLineFault(here);
        }
        if (step == Step.WAIT) {
            if (t < waitS) {
                return null;
            }
            step = backedOff ? Step.DRIVE : Step.OFF_WALL;
        }
        if (legActive && busy && t - legT > LEG_TIMEOUT_S) {
            return fault(String.format(java.util.Locale.US, "leg %d still driving after %.0f s (blocked?) - stopped",
                    leg + 1, LEG_TIMEOUT_S));
        }
        if (legActive && t - legT > BUSY_GRACE_S && !busy) {
            legActive = false;
            leg++;
            if (step == Step.OFF_WALL) {
                backedOff = true;
                step = mode == ParkPlan.Mode.LEAVE_BALLS && t < waitS ? Step.WAIT : Step.DRIVE;
                if (step == Step.WAIT) {
                    return null;
                }
            }
            if (leg >= legs.size()) {
                step = Step.DONE;
                return null;
            }
        }
        if (!legActive) {
            // review: a leg (re)starts only from INSIDE its corridor (e.g. after a localization dropout) - Pedro would
            // otherwise drive a fresh straight line from wherever the robot is
            if (here != null && offCorridor(here)) {
                return offLineFault(here);
            }
            legActive = true;
            legT = t;
            return legs.get(leg);
        }
        return null;
    }

    private AutoField.Pose offLineFault(AutoField.Pose here) {
        return fault(String.format(java.util.Locale.US, "leg %d: %.0f in off its line - stopped", Math.min(leg,
                legs.size() - 1) + 1, offLineIn(here)));
    }

    /** review 2: the drive-write gate (GatedDrivetrain): why no power may be written at {@code t} (null = it may) */
    public static String driveRefusal(double t) {
        return t >= DRIVE_CUT_S ? String.format(java.util.Locale.US, "%.0f s drive cut", DRIVE_CUT_S) : null;
    }

    /** the OpMode may run the follower this loop (not cut / faulted): checked BEFORE follower.update() */
    public static boolean followerMayRun(double t, Step step) {
        return t < DRIVE_CUT_S && step != Step.FAULT && step != Step.DONE;
    }

    private AutoField.Pose fault(String why) {
        step = Step.FAULT;
        legActive = false;
        fault = why;
        return null;
    }

    /** why it stopped (null = no fault) */
    public String fault() {
        return fault;
    }

    private boolean offCorridor(AutoField.Pose here) {
        return offLineIn(here) > CORRIDOR_IN;
    }

    /** distance (in) from the robot to the current leg's line (from the previous leg's end / the start) */
    double offLineIn(AutoField.Pose here) {
        int i = Math.min(leg, legs.size() - 1);
        AutoField.Pose a = i == 0 ? start : legs.get(i - 1), b = legs.get(i);
        if (a == null) {
            return 0;
        }
        double dx = b.x - a.x, dy = b.y - a.y, len2 = dx * dx + dy * dy;
        double u = len2 < 1e-9 ? 0 : Math.max(0, Math.min(1, ((here.x - a.x) * dx + (here.y - a.y) * dy) / len2));
        return Math.hypot(here.x - (a.x + u * dx), here.y - (a.y + u * dy));
    }

    /** true = a leg is being followed (the OpMode must stop driving when this turns false outside DRIVE / OFF_WALL) */
    public boolean legActive() {
        return legActive;
    }

    public Step step() {
        return step;
    }

    public int leg() {
        return leg;
    }

    public double waitS() {
        return waitS;
    }
}
