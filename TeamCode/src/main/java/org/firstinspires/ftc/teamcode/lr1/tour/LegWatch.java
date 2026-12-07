package org.firstinspires.ftc.teamcode.lr1.tour;

/**
 * Is a Pedro leg still getting somewhere? (pure Java, unit tested). Progress = the distance to the leg's end shrinking
 * by at least {@code progressIn}. A slow robot that keeps closing in is MOVING however slowly it goes. No progress for
 * {@code shortS} within {@code nearEndIn} of the end = SHORT (Pedro's braking ran out of push just before the end: take
 * the stop as reached and log the error); no progress for {@code stuckS} anywhere else = STUCK.
 */
public final class LegWatch {
    public enum Verdict { MOVING, SHORT, STUCK }

    private final double stuckS, shortS, progressIn, nearEndIn;
    private double best = Double.POSITIVE_INFINITY, bestT = 0;

    public LegWatch(double stuckS, double shortS, double progressIn, double nearEndIn) {
        this.stuckS = stuckS;
        this.shortS = shortS;
        this.progressIn = progressIn;
        this.nearEndIn = nearEndIn;
    }

    public void start(double t, double distToEnd) {
        best = distToEnd;
        bestT = t;
    }

    public Verdict update(double t, double distToEnd) {
        if (distToEnd <= best - progressIn) {
            best = distToEnd;
            bestT = t;
        }
        double still = t - bestT;
        if (distToEnd <= nearEndIn && still >= shortS) {
            return Verdict.SHORT;
        }
        return still >= stuckS ? Verdict.STUCK : Verdict.MOVING;
    }

    /** seconds since the last progress */
    public double stillS(double t) {
        return t - bestT;
    }
}
