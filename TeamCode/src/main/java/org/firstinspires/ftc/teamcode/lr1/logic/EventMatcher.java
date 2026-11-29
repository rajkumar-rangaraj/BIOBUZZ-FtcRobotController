package org.firstinspires.ftc.teamcode.lr1.logic;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Scores detector edges against the operator's ground truth (button presses: 1 = a single ball entered the nip,
 * 2 = two touching balls). Each edge goes to the nearest press whose window [press - early, press + late] holds it;
 * edges outside every window are FALSE edges. Pure Java (unit tested).
 */
public class EventMatcher {
    public double earlyS = 0.4;
    public double lateS = 0.8;

    private final List<double[]> truth = new ArrayList<>();   // {t, balls}
    private final List<Double> edges = new ArrayList<>();

    public void addTruth(double t, int balls) {
        truth.add(new double[]{t, balls});
    }

    public void addEdge(double t) {
        edges.add(t);
    }

    public void reset() {
        truth.clear();
        edges.clear();
    }

    public static class Result {
        public int singles, singleHit, singleMiss, singleDouble;
        public int pairs, pairResolved, pairMerged, pairMissed;
        public int falseEdges, edges;

        /** singles seen exactly once / all singles */
        public double singleHitRate() {
            return singles == 0 ? Double.NaN : (double) singleHit / singles;
        }

        public String summary() {
            return String.format(Locale.US,
                    "singles %d: hit %d, MISS %d, DOUBLE %d | pairs %d: 2 edges %d, MERGED %d, missed %d | false %d",
                    singles, singleHit, singleMiss, singleDouble, pairs, pairResolved, pairMerged, pairMissed, falseEdges);
        }
    }

    public Result evaluate() {
        int[] got = new int[truth.size()];
        Result r = new Result();
        r.edges = edges.size();
        for (double e : edges) {
            int best = -1;
            double bestD = Double.MAX_VALUE;
            for (int i = 0; i < truth.size(); i++) {
                double tt = truth.get(i)[0];
                if (e >= tt - earlyS && e <= tt + lateS) {
                    double d = Math.abs(e - tt);
                    if (d < bestD) {
                        bestD = d;
                        best = i;
                    }
                }
            }
            if (best < 0) {
                r.falseEdges++;
            } else {
                got[best]++;
            }
        }
        for (int i = 0; i < truth.size(); i++) {
            int balls = (int) truth.get(i)[1];
            if (balls <= 1) {
                r.singles++;
                if (got[i] == 0) {
                    r.singleMiss++;
                } else if (got[i] == 1) {
                    r.singleHit++;
                } else {
                    r.singleDouble++;
                }
            } else {
                r.pairs++;
                if (got[i] == 0) {
                    r.pairMissed++;
                } else if (got[i] == 1) {
                    r.pairMerged++;
                } else {
                    r.pairResolved++;
                }
            }
        }
        return r;
    }

    public int truthBalls() {
        int n = 0;
        for (double[] t : truth) {
            n += (int) t[1];
        }
        return n;
    }

    public int presses() {
        return truth.size();
    }

    /** seconds since the last press (for "quiet" noise windows); +inf if none */
    public double sinceLastTruth(double now) {
        return truth.isEmpty() ? Double.POSITIVE_INFINITY : now - truth.get(truth.size() - 1)[0];
    }
}
