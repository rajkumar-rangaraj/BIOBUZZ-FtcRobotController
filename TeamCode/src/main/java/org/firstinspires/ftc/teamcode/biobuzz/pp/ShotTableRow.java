package org.firstinspires.ftc.teamcode.biobuzz.pp;

import org.firstinspires.ftc.teamcode.biobuzz.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.biobuzz.ShotResults;

import java.util.Locale;

/**
 * One row of the shot table (BioBuzz Shot Table): what the balls did at one distance and one flywheel speed, and the
 * CSV line it is saved as (/sdcard/BioBuzzLogs/shot_table.csv). No FTC SDK dependency: unit-tested (ShotTableRowTest).
 */
public final class ShotTableRow {

    public static final String HEADER = "time,alliance,pose_dist_in,camera_dist_in,dist_diff_in,tags,cell,speed_target,"
            + "speed_actual_avg,battery_v,in,short,long,side,table_speed_at_pose_dist";
    /** Pose and camera distances further apart than this: the row is suspect (don't save). */
    public static final double MAX_DIFF_IN = 3.0;
    public static final double MIN_SPEED = 1000;
    public static final double MAX_SPEED = BioBuzzConstants.LAUNCHER_MAX_VELOCITY;

    private final int[] counts = new int[ShotResults.Result.values().length];
    private double speedSum = 0;
    private int speedN = 0;
    private double rowTarget = Double.NaN;
    private boolean mixedSpeed = false;

    /** LB + D-pad: UP = LONG, DOWN = SHORT, LEFT = SIDE, RIGHT = IN (null: none pressed). */
    public static ShotResults.Result labelFor(boolean up, boolean down, boolean left, boolean right) {
        return up ? ShotResults.Result.LONG : down ? ShotResults.Result.SHORT : left ? ShotResults.Result.SIDE
                : right ? ShotResults.Result.IN : null;
    }

    /** The manual speed after a D-pad step, kept in MIN_SPEED..MAX_SPEED. */
    public static double adjustSpeed(double speed, double delta) {
        return Math.max(MIN_SPEED, Math.min(MAX_SPEED, speed + delta));
    }

    /** Pose minus camera distance (NaN if either is missing). */
    public static double diff(double poseDistIn, double camDistIn) {
        return poseDistIn - camDistIn;
    }

    /** Why the distances can't be trusted for this row, or null when they agree. */
    public static String distanceWarning(double poseDistIn, double camDistIn) {
        if (Double.isNaN(poseDistIn)) {
            return "no pose distance";
        }
        if (Double.isNaN(camDistIn)) {
            return "no camera";
        }
        return Math.abs(diff(poseDistIn, camDistIn)) > MAX_DIFF_IN ? "DIFF > 3 in: don't save" : null;
    }

    /** A label for one ball, at the flywheel target it was shot with. */
    public void label(ShotResults.Result r, double targetTps) {
        counts[r.ordinal()]++;
        noteTarget(targetTps);
    }

    /** A launched ball (BallCounter): its flywheel speed at launch, for the row's average. */
    public void ballLaunched(double launchTps, double targetTps) {
        if (!Double.isNaN(launchTps) && !Double.isInfinite(launchTps)) {
            speedSum += launchTps;
            speedN++;
        }
        noteTarget(targetTps);
    }

    private void noteTarget(double targetTps) {
        if (Double.isNaN(rowTarget)) {
            rowTarget = targetTps;
        } else if (Math.abs(targetTps - rowTarget) > 0.5) {
            mixedSpeed = true;
        }
    }

    public int count(ShotResults.Result r) {
        return counts[r.ordinal()];
    }

    public int total() {
        int n = 0;
        for (int c : counts) {
            n += c;
        }
        return n;
    }

    /** Balls seen launched in this row (with a speed). */
    public int balls() {
        return speedN;
    }

    /** The average launch speed of this row's balls, else currentTps. */
    public double actualAvg(double currentTps) {
        return speedN > 0 ? speedSum / speedN : currentTps;
    }

    /** The flywheel target changed during this row (its balls weren't all shot at one speed). */
    public boolean mixedSpeed() {
        return mixedSpeed;
    }

    /** The flywheel target of this row: latched at its first label / launched ball (NaN: none yet). */
    public double rowTarget() {
        return rowTarget;
    }

    /** Why this row can't be saved, or null. */
    public String refuseReason() {
        if (total() == 0) {
            return "no counts in this row (LB + D-pad after each ball)";
        }
        return mixedSpeed ? "speed changed during this row: LB+X to clear" : null;
    }

    public void clear() {
        java.util.Arrays.fill(counts, 0);
        speedSum = 0;
        speedN = 0;
        rowTarget = Double.NaN;
        mixedSpeed = false;
    }

    /** The CSV line (HEADER's columns); missing numbers are empty. */
    public String csvLine(String time, String alliance, double poseDistIn, double camDistIn, int tags, String cell,
                          double targetTps, double actualAvgTps, double batteryV, double tableTps) {
        return String.join(",", csv(time), csv(alliance), num("%.1f", poseDistIn), num("%.1f", camDistIn),
                num("%.1f", diff(poseDistIn, camDistIn)), String.valueOf(tags), csv(cell), num("%.0f", targetTps),
                num("%.0f", actualAvgTps), num("%.2f", batteryV), String.valueOf(count(ShotResults.Result.IN)),
                String.valueOf(count(ShotResults.Result.SHORT)), String.valueOf(count(ShotResults.Result.LONG)),
                String.valueOf(count(ShotResults.Result.SIDE)), num("%.0f", tableTps));
    }

    private static String num(String format, double v) {
        return Double.isNaN(v) || Double.isInfinite(v) ? "" : String.format(Locale.US, format, v);
    }

    private static String csv(String s) {
        if (s == null) {
            return "";
        }
        return s.contains(",") || s.contains("\"") ? "\"" + s.replace("\"", "\"\"") + "\"" : s;
    }
}
