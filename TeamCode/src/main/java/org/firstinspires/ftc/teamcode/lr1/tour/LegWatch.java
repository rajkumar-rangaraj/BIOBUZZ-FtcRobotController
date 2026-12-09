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

    public enum Arrival { ACCEPT, RETRY, GIVE_UP }

    /**
     * 9 Dec reviews: how close a leg must end to count as reached = half the leg's length, at least {@code minIn}, at
     * most {@code maxIn}. A full tile leg keeps the old 3 in SHORT window (Pedro's end-of-path control often stalls
     * ~3 in off on LR1 and a retry would stall the same way); a short line-up must really be driven (never skipped).
     */
    public static double arriveTolIn(double legLengthIn, double minIn, double maxIn) {
        return Math.max(minIn, Math.min(maxIn, 0.5 * legLengthIn));
    }

    /**
     * 9 Dec (centre-to-centre tour; GPT review): a leg that ended (Pedro done, or SHORT) counts as reached only within
     * {@code tolIn} of its stop - some line-up / HOME legs are shorter than the 3 in SHORT window, so they must not be
     * skipped. Further off: drive the same leg again ({@code retriesUsed} < {@code maxRetries}), then GIVE_UP (STUCK).
     */
    public static Arrival judge(double toTargetIn, double tolIn, int retriesUsed, int maxRetries) {
        if (toTargetIn <= tolIn) {
            return Arrival.ACCEPT;
        }
        return retriesUsed < maxRetries ? Arrival.RETRY : Arrival.GIVE_UP;
    }
}
