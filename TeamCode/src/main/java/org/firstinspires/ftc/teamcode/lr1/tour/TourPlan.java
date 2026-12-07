package org.firstinspires.ftc.teamcode.lr1.tour;

import org.firstinspires.ftc.teamcode.fieldtour.FieldMap;
import org.firstinspires.ftc.teamcode.lr1.localization.StartPoses;

import java.util.ArrayList;
import java.util.List;

/**
 * LR1 Field Tour route (pure Java, unit tested). Frame = {@link FieldMap} seen from OUR side: our alliance wall at
 * -x, the HIVE at the centre, heading 0 = facing the HIVE (the field is the same turned 180 deg for BLUE, so one plan
 * works for both alliances).
 *
 * Start: robot BACK against the middle of our alliance wall (y 0), intake facing the HIVE. The robot never turns
 * (heading 0 all the way), so its footprint is a fixed box: intake {@link #FRONT_IN} ahead of the Pinpoint tracking
 * centre, back {@link #REAR_IN} behind, {@link #HALF_W_IN} each side. It visits every tile, row by row
 * ({@link #ROUTE}: mostly forward / back, sideways only between rows), including the 4 under the HIVE: it drives in
 * under it from the open sides, between the HIVE frame's end legs (x +-24.75). Every move is straight forward / back
 * or straight sideways. A tile's stop is moved off the tile centre only as far as the walls, a HIVE leg or a FLOWER need.
 * Then it goes home, {@link #HOME_GAP_IN} in front of the start.
 */
public final class TourPlan {
    private TourPlan() {
    }

    /** CAD start_size: 453.5 mm long (intake +240 mm, back -213.5 mm from the CAD origin), 412 mm wide (signs) */
    public static final double FRONT_IN = StartPoses.FRONT_TO_TRACKING_IN;
    public static final double REAR_IN = (213.5 - 10.5) / 25.4;
    public static final double HALF_W_IN = 206.0 / 25.4;

    public static final double WALL = FieldMap.FIELD_HALF_IN;
    public static final double WALL_GAP_IN = 2.0, LEG_GAP_IN = 2.0, FLOWER_GAP_IN = 1.5;
    /** HIVE frame end legs (the A-frames carrying the see-saw axle): bands at |x| 23.25 .. 24.75, |y| <= 19.5 */
    public static final double LEG_OUTER_X = FieldMap.HIVE_FRAME_HALF_X_IN, LEG_T_IN = 1.5;
    public static final double LEG_HALF_Y = FieldMap.HIVE_FRAME_HALF_Y_IN;
    public static final double FLOWER_R_IN = 3.7;
    /** home = the start, this far off the wall (no pushing into it; the gap is measured by hand) */
    public static final double HOME_GAP_IN = 1.0;

    public static final class Stop {
        public final double x, y;
        public final String label;
        public final boolean tile;

        Stop(double x, double y, String label, boolean tile) {
            this.x = x;
            this.y = y;
            this.label = label;
            this.tile = tile;
        }

        @Override
        public String toString() {
            return String.format("%s (%.1f, %.1f)", label, x, y);
        }
    }

    public static double startX() {
        return -WALL + REAR_IN;
    }

    public static double startY() {
        return 0.0;
    }

    /** footprint problem at a centre position (heading 0), null = clear; the walls only when checkWalls */
    public static String problem(double cx, double cy, boolean checkWalls) {
        double x0 = cx - REAR_IN, x1 = cx + FRONT_IN, y0 = cy - HALF_W_IN, y1 = cy + HALF_W_IN;
        if (checkWalls && (x0 < -WALL + WALL_GAP_IN - 1e-9 || x1 > WALL - WALL_GAP_IN + 1e-9
                || y0 < -WALL + WALL_GAP_IN - 1e-9 || y1 > WALL - WALL_GAP_IN + 1e-9)) {
            return "too close to a wall";
        }
        for (int s = -1; s <= 1; s += 2) {
            double a = s * LEG_OUTER_X, b = s * (LEG_OUTER_X - LEG_T_IN);
            double lx0 = Math.min(a, b) - LEG_GAP_IN, lx1 = Math.max(a, b) + LEG_GAP_IN;
            if (x1 > lx0 && x0 < lx1 && y1 > -LEG_HALF_Y - LEG_GAP_IN && y0 < LEG_HALF_Y + LEG_GAP_IN) {
                return "HIVE leg";
            }
        }
        for (FieldMap.Place p : FieldMap.Place.values()) {
            if (!p.name().startsWith("FLOWER")) {
                continue;
            }
            double nx = Math.max(x0, Math.min(p.x, x1)), ny = Math.max(y0, Math.min(p.y, y1));
            if (Math.hypot(nx - p.x, ny - p.y) < FLOWER_R_IN + FLOWER_GAP_IN) {
                return p.label;
            }
        }
        return null;
    }

    /**
     * null = every point of every leg is clear (sampled every 0.25 in). The first leg (off the start wall) and the
     * last (home) are not checked against the alliance wall they start / end next to.
     */
    public static String pathProblem(List<Stop> stops) {
        double px = startX(), py = startY();
        for (int i = 0; i < stops.size(); i++) {
            Stop s = stops.get(i);
            String p = segmentProblem(px, py, s.x, s.y, wallsChecked(i, stops.size()));
            if (p != null) {
                return "leg to " + s + " " + p;
            }
            px = s.x;
            py = s.y;
        }
        return null;
    }

    /** the walls count for every leg except the first (off the start wall) and the last (home) */
    public static boolean wallsChecked(int index, int size) {
        return index != 0 && index != size - 1;
    }

    /** null = every point of the straight move (x0, y0) -> (x1, y1) is clear (sampled every 0.25 in) */
    public static String segmentProblem(double x0, double y0, double x1, double y1, boolean checkWalls) {
        int n = (int) Math.ceil(Math.hypot(x1 - x0, y1 - y0) / 0.25) + 1;
        for (int k = 0; k <= n; k++) {
            double x = x0 + (x1 - x0) * k / n, y = y0 + (y1 - y0) * k / n;
            String p = problem(x, y, checkWalls);
            if (p != null) {
                return "at (" + String.format("%.1f, %.1f", x, y) + "): " + p;
            }
        }
        return null;
    }

    /** the next move: to {@code target}, or {@code blocked} = why no move is safe */
    public static final class Move {
        public final Stop target;
        public final boolean recovery;
        public final String blocked;

        Move(Stop target, boolean recovery, String blocked) {
            this.target = target;
            this.recovery = recovery;
            this.blocked = blocked;
        }
    }

    /**
     * How to get to stop {@code i} from where the robot REALLY is (x, y) - after a SHORT stop or a STUCK / STOP it is
     * not on the planned stop, and the planned route was only checked from planned stops. Straight to stop i if that
     * move is clear; otherwise back to the planned stop i-1 first (recovery) if THAT move is clear; otherwise blocked.
     */
    public static Move nextMove(List<Stop> plan, int i, double x, double y) {
        Stop s = plan.get(i);
        String p = segmentProblem(x, y, s.x, s.y, wallsChecked(i, plan.size()));
        if (p == null) {
            return new Move(s, false, null);
        }
        if (i > 0) {
            Stop back = plan.get(i - 1);
            if (segmentProblem(x, y, back.x, back.y, wallsChecked(i - 1, plan.size())) == null) {
                return new Move(back, true, null);
            }
        }
        return new Move(null, false, String.format("from (%.1f, %.1f) to %s: %s", x, y, s, p));
    }

    /**
     * The tile order {column, row} (1-based). Consecutive tiles share a row (a FORWARD / BACK move) or a column (a
     * SIDEWAYS move). 6 Dec: LR1 strafes badly under Pedro at low speed, so the tour drives along the rows wherever it
     * can: rows 1, 2, 5, 6 end to end; rows 3 and 4 are cut by the HIVE end legs (x +-24.75, |y| <= 19.5) into 2 x 2
     * blocks (left, under the HIVE, right), each entered sideways. 14 sideways moves instead of 37.
     */
    static final int[][] ROUTE = {
            {1, 4}, {2, 4}, {2, 3}, {1, 3}, {1, 2},
            {1, 1}, {2, 1}, {3, 1}, {4, 1}, {5, 1}, {6, 1},
            {6, 2}, {5, 2}, {5, 3}, {6, 3}, {6, 4}, {5, 4}, {5, 5}, {6, 5},
            {6, 6}, {5, 6}, {4, 6}, {3, 6}, {2, 6}, {1, 6},
            {1, 5}, {2, 5}, {3, 5}, {4, 5},
            {4, 4}, {3, 4}, {3, 3}, {4, 3},                                      // under the HIVE
            {4, 2}, {3, 2}, {2, 2}};

    /** the tour: off the wall, 36 tiles row by row ({@link #ROUTE}), home */
    public static List<Stop> plan() {
        List<Stop> out = new ArrayList<>();
        int n = FieldMap.TILES;
        double[] col = new double[n];
        for (int c = 0; c < n; c++) {
            col[c] = columnX(FieldMap.tileCentreX(c + 1));
        }
        out.add(new Stop(col[0], startY(), "off the wall", false));
        double px = col[0], py = startY();
        for (int i = 0; i < ROUTE.length; ) {
            int r = ROUTE[i][1], j = i;
            while (j + 1 < ROUTE.length && ROUTE[j + 1][1] == r) {
                j++;
            }
            // one y for the whole run along the row, so every move in it is straight forward / back
            double x0 = col[ROUTE[i][0] - 1], x1 = col[ROUTE[j][0] - 1];
            double y = lineY(rowY(x0, FieldMap.tileCentreY(r)), x0, x1);
            for (int k = i; k <= j; k++) {
                int c = ROUTE[k][0];
                out.add(new Stop(col[c - 1], y, "tile C" + c + " R" + r, true));
            }
            px = x1;
            py = y;
            i = j + 1;
        }
        // home: along the last row back to column 1 (clear of the HIVE and the FLOWERs), then to the start
        double hy = lineY(py, px, col[0]);
        if (Math.abs(hy - py) > 1e-9) {
            out.add(new Stop(px, hy, "to the home row", false));
        }
        out.add(new Stop(col[0], hy, "back to column 1", false));
        out.add(new Stop(col[0], startY(), "in front of the start", false));
        out.add(new Stop(startX() + HOME_GAP_IN, startY(), "HOME", false));
        return out;
    }

    /** the column's x: the tile centre moved (nearest first) until the whole column is clear */
    static double columnX(double cx) {
        double x = Math.max(-WALL + WALL_GAP_IN + REAR_IN, Math.min(WALL - WALL_GAP_IN - FRONT_IN, cx));
        for (int i = 0; i <= 400; i++) {
            for (int dir = -1; dir <= 1; dir += 2) {
                double tx = x + dir * i * 0.05;
                if (columnClear(tx)) {
                    return tx;
                }
            }
        }
        throw new IllegalStateException("no clear x near column " + cx);
    }

    /** the middle of the column (the FLOWERs on the side walls are handled at the column ends by rowY) */
    private static boolean columnClear(double x) {
        for (double y = -WALL + WALL_GAP_IN + HALF_W_IN + 6.0; y <= WALL - WALL_GAP_IN - HALF_W_IN - 6.0; y += 0.25) {
            if (problem(x, y, true) != null) {
                return false;
            }
        }
        return true;
    }

    /** the stop's y on its column: the tile centre, moved toward the middle until clear */
    static double rowY(double x, double cy) {
        double y = Math.max(-WALL + WALL_GAP_IN + HALF_W_IN, Math.min(WALL - WALL_GAP_IN - HALF_W_IN, cy));
        double step = y > 0 ? -0.05 : 0.05;
        for (int i = 0; i <= 400; i++) {
            if (problem(x, y + i * step, true) == null) {
                return y + i * step;
            }
        }
        throw new IllegalStateException("no clear y near " + x + ", " + cy);
    }

    /** a y near y0 (toward the middle) where the straight move x0 -> x1 is clear all the way */
    static double lineY(double y0, double x0, double x1) {
        double step = y0 > 0 ? -0.05 : 0.05;
        for (int i = 0; i <= 600; i++) {
            double y = y0 + i * step;
            boolean ok = true;
            for (double t = 0; t <= 1.0 + 1e-9 && ok; t += 0.005) {
                ok = problem(x0 + (x1 - x0) * t, y, true) == null;
            }
            if (ok) {
                return y;
            }
        }
        throw new IllegalStateException("no clear row near " + y0);
    }
}
