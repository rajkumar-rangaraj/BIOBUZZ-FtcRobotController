package org.firstinspires.ftc.teamcode.lr1.logic;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

/**
 * Distance to the CELL -> flywheel RPM (and, optionally, time of flight): straight-line interpolation in a sorted
 * table, clamped at both ends (no extrapolation: outside the table the nearest end value is used). Pure Java.
 */
public class ShotTable {
    private final double[] dist, rpm, tof;

    public ShotTable(double[] dist, double[] rpm) {
        this(dist, rpm, null);
    }

    /** @param tof time of flight per distance (s); null = unknown ({@link #tofAt} gives 0: no shoot-on-move lead) */
    public ShotTable(double[] dist, double[] rpm, double[] tof) {
        if (dist == null || rpm == null || dist.length != rpm.length || dist.length == 0) {
            throw new IllegalArgumentException("table needs equal, non-empty distance and RPM arrays");
        }
        if (tof != null && tof.length != dist.length) {
            throw new IllegalArgumentException("time-of-flight array must match the distances");
        }
        for (int i = 1; i < dist.length; i++) {
            if (!(dist[i] > dist[i - 1])) {
                throw new IllegalArgumentException("distances must be strictly increasing");
            }
        }
        this.dist = dist.clone();
        this.rpm = rpm.clone();
        this.tof = tof == null ? null : tof.clone();
    }

    /** the table from ShotTableData (via LR1Config; sim values - TUNE with TEST_PLAN S0 / S2), with time of flight */
    public static ShotTable lr1() {
        return new ShotTable(LR1Config.SHOT_DIST_IN, LR1Config.SHOT_RPM, ShotTableData.TIME_OF_FLIGHT_S);
    }

    public double rpmAt(double distance) {
        return interp(rpm, distance);
    }

    /** time of flight (s) at a distance; 0 when the table has none; NaN for a NaN distance */
    public double tofAt(double distance) {
        if (tof == null) {
            return Double.isNaN(distance) ? Double.NaN : 0.0;
        }
        return interp(tof, distance);
    }

    private double interp(double[] y, double distance) {
        if (Double.isNaN(distance)) {
            return Double.NaN;
        }
        if (distance <= dist[0]) {
            return y[0];
        }
        int n = dist.length;
        if (distance >= dist[n - 1]) {
            return y[n - 1];
        }
        int i = 1;
        while (dist[i] < distance) {
            i++;
        }
        double f = (distance - dist[i - 1]) / (dist[i] - dist[i - 1]);
        return y[i - 1] + f * (y[i] - y[i - 1]);
    }

    public boolean inRange(double distance) {
        return distance >= dist[0] && distance <= dist[dist.length - 1];
    }

    public double minDistance() {
        return dist[0];
    }

    public double maxDistance() {
        return dist[dist.length - 1];
    }

    /** shooter: 28 ticks per motor rev, belt 1:1 to the flywheel */
    public static double rpmToTicksPerS(double rpm) {
        return rpm * LR1Config.TICKS_6000 / 60.0;
    }

    public static double ticksPerSToRpm(double tps) {
        return tps * 60.0 / LR1Config.TICKS_6000;
    }
}
