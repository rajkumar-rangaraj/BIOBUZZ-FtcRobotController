package org.firstinspires.ftc.teamcode.lr1.logic;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

/**
 * Distance to the CELL -> flywheel RPM: straight-line interpolation in a sorted table, clamped at both ends (no
 * extrapolation: outside the table the nearest end value is used). Pure Java.
 */
public class ShotTable {
    private final double[] dist, rpm;

    public ShotTable(double[] dist, double[] rpm) {
        if (dist == null || rpm == null || dist.length != rpm.length || dist.length == 0) {
            throw new IllegalArgumentException("table needs equal, non-empty distance and RPM arrays");
        }
        for (int i = 1; i < dist.length; i++) {
            if (!(dist[i] > dist[i - 1])) {
                throw new IllegalArgumentException("distances must be strictly increasing");
            }
        }
        this.dist = dist.clone();
        this.rpm = rpm.clone();
    }

    /** the table from LR1Config (sim values - TUNE with TEST_PLAN S0 / S2) */
    public static ShotTable lr1() {
        return new ShotTable(LR1Config.SHOT_DIST_IN, LR1Config.SHOT_RPM);
    }

    public double rpmAt(double distance) {
        if (Double.isNaN(distance)) {
            return Double.NaN;
        }
        if (distance <= dist[0]) {
            return rpm[0];
        }
        int n = dist.length;
        if (distance >= dist[n - 1]) {
            return rpm[n - 1];
        }
        int i = 1;
        while (dist[i] < distance) {
            i++;
        }
        double f = (distance - dist[i - 1]) / (dist[i] - dist[i - 1]);
        return rpm[i - 1] + f * (rpm[i] - rpm[i - 1]);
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
