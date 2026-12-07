package org.firstinspires.ftc.teamcode.lr1.pedro;

import java.util.List;

/**
 * Time, distance and speed of one Pedro leg (pure Java, unit tested) for LR1 Pedro Strafe Test.
 * OK = Pedro finished the leg and the robot reached at least {@link #SLOW_FRACTION} of Pedro's target speed;
 * SLOW = it finished but never got near that speed; STALLED = it did not finish before the time-out.
 */
public final class LegStats {
    public enum Verdict { OK, SLOW, STALLED }

    public static final double SLOW_FRACTION = 0.5;

    public final String name;
    public final double targetSpeed;
    private double t0, x0, y0, t1, x1, y1, peak;
    private boolean finished;

    /** @param targetSpeed Pedro's target speed for the leg (in/s): fraction x top speed in that direction */
    public LegStats(String name, double targetSpeed) {
        this.name = name;
        this.targetSpeed = targetSpeed;
    }

    public void start(double t, double x, double y) {
        t0 = t1 = t;
        x0 = x1 = x;
        y0 = y1 = y;
        peak = 0;
        finished = false;
    }

    /** every loop; speed = the localizer's speed (in/s) */
    public void sample(double t, double x, double y, double speed) {
        t1 = t;
        x1 = x;
        y1 = y;
        if (Double.isFinite(speed)) {
            peak = Math.max(peak, Math.abs(speed));
        }
    }

    /** @param pedroDone Pedro reported the leg done (not a time-out / stop) */
    public void finish(double t, double x, double y, boolean pedroDone) {
        sample(t, x, y, Double.NaN);
        finished = pedroDone;
    }

    public double seconds() {
        return t1 - t0;
    }

    public double distance() {
        return Math.hypot(x1 - x0, y1 - y0);
    }

    public double avgSpeed() {
        return seconds() > 0 ? distance() / seconds() : 0;
    }

    public double peakSpeed() {
        return peak;
    }

    public Verdict verdict() {
        if (!finished) {
            return Verdict.STALLED;
        }
        return peak < SLOW_FRACTION * targetSpeed ? Verdict.SLOW : Verdict.OK;
    }

    /**
     * One line for the whole test: PASS when every leg is OK; otherwise FAIL naming the bad legs, with a hint when
     * only the sideways legs are bad.
     */
    public static String overall(List<LegStats> legs, List<Boolean> sideways) {
        StringBuilder bad = new StringBuilder();
        boolean badSide = false, badFwd = false;
        for (int i = 0; i < legs.size(); i++) {
            if (legs.get(i).verdict() != Verdict.OK) {
                bad.append(bad.length() == 0 ? "" : ", ").append(legs.get(i).name).append(' ')
                        .append(legs.get(i).verdict());
                if (sideways.get(i)) {
                    badSide = true;
                } else {
                    badFwd = true;
                }
            }
        }
        if (legs.isEmpty()) {
            return "NO LEGS RUN";
        }
        if (bad.length() == 0) {
            return "PASS: Pedro strafes and drives properly";
        }
        return "FAIL: " + bad + (badSide && !badFwd ? " -> sideways too weak (on raw power? else try Y boost)" : "");
    }

    @Override
    public String toString() {
        return String.format("%s: %.1f s  %.1f in  avg %.1f  peak %.1f in/s (target %.0f)  %s", name, seconds(),
                distance(), avgSpeed(), peakSpeed(), targetSpeed, verdict());
    }
}
