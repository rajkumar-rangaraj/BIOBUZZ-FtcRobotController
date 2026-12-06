package org.firstinspires.ftc.teamcode.lr1.auto;

import org.firstinspires.ftc.teamcode.auto.AutoField;

import java.util.List;

/**
 * Step machine of the parking AUTOs (pure Java, unit tested). {@link #update} returns the pose of a leg to START
 * following this loop (null = nothing new); the OpMode follows it with Pedro.
 * <ul>
 *   <li>PARK_ONLY: WAIT (until the wait time) -> BACK_OFF -> DRIVE (legs to the slot) -> DONE.</li>
 *   <li>LEAVE_BALLS: BACK_OFF at once -> WAIT (until the wait time, counted from the AUTO start) -> DRIVE -> DONE.</li>
 * </ul>
 * Localization unhealthy this loop: the leg is dropped (the OpMode stops driving) and restarted from the real pose once
 * healthy. A latched loss = FAULT: never drives again. A leg that is still busy after {@link #LEG_TIMEOUT_S} (e.g.
 * pushed against another robot) is given up and the next one starts.
 */
public final class ParkSequencer {
    public enum Step { WAIT, BACK_OFF, DRIVE, DONE, FAULT }

    public static final double LEG_TIMEOUT_S = 6.0;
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

    public ParkSequencer(List<AutoField.Pose> legs, ParkPlan.Mode mode, double waitS) {
        this.legs = legs;
        this.mode = mode;
        this.waitS = ParkPlan.clampWait(waitS);
        step = mode == ParkPlan.Mode.LEAVE_BALLS || this.waitS <= 0 ? Step.BACK_OFF : Step.WAIT;
    }

    /**
     * @param t            seconds since the AUTO start
     * @param healthyNow   localization healthy this loop
     * @param latchedFault non-null = latched localization loss
     * @param busy         Pedro is following a path
     * @return the leg pose to start following now, or null
     */
    public AutoField.Pose update(double t, boolean healthyNow, String latchedFault, boolean busy) {
        if (step == Step.DONE || step == Step.FAULT) {
            return null;
        }
        if (latchedFault != null) {
            step = Step.FAULT;
            legActive = false;
            return null;
        }
        if (!healthyNow) {
            legActive = false;          // restart this leg from the real pose once healthy
            return null;
        }
        if (step == Step.WAIT) {
            if (t < waitS) {
                return null;
            }
            step = backedOff ? Step.DRIVE : Step.BACK_OFF;
        }
        if (legActive && t - legT > BUSY_GRACE_S && (!busy || t - legT > LEG_TIMEOUT_S)) {
            legActive = false;
            leg++;
            if (step == Step.BACK_OFF) {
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
            legActive = true;
            legT = t;
            return legs.get(leg);
        }
        return null;
    }

    /** true = a leg is being followed (the OpMode must stop driving when this turns false outside DRIVE / BACK_OFF) */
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
