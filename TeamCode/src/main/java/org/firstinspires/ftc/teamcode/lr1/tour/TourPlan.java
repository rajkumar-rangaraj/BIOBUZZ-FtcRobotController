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
 * centre, back {@link #REAR_IN} behind, {@link #HALF_W_IN} each side. It visits every tile, column by column (snake),
 * including the 4 under the HIVE: it drives under it between the HIVE frame's end legs (x +-24.75, the open sides).
 * A tile's stop is moved off the tile centre only as far as the walls, a HIVE leg or a FLOWER need. Then it goes home,
 * {@link #HOME_GAP_IN} in front of the start.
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
            boolean endLeg = i == 0 || i == stops.size() - 1;
            int n = (int) Math.ceil(Math.hypot(s.x - px, s.y - py) / 0.25) + 1;
            for (int k = 0; k <= n; k++) {
                double x = px + (s.x - px) * k / n, y = py + (s.y - py) * k / n;
                String p = problem(x, y, !endLeg);
                if (p != null) {
                    return "leg to " + s + " at (" + String.format("%.1f, %.1f", x, y) + "): " + p;
                }
            }
            px = s.x;
            py = s.y;
        }
        return null;
    }

    /** the tour: off the wall, 36 tiles column by column (snake), home */
    public static List<Stop> plan() {
        List<Stop> out = new ArrayList<>();
        int n = FieldMap.TILES;
        double[] col = new double[n];
        for (int c = 0; c < n; c++) {
            col[c] = columnX(FieldMap.tileCentreX(c + 1));
        }
        out.add(new Stop(col[0], startY(), "off the wall", false));
        double px = col[0], py = startY();
        for (int c = 0; c < n; c++) {
            for (int k = 0; k < n; k++) {
                int r = c % 2 == 0 ? k : n - 1 - k;                      // snake: up, down, up ...
                double y = rowY(col[c], FieldMap.tileCentreY(r + 1));
                if (k == 0 && c > 0) {
                    // column change along the end row: on a y clear for the whole move (FLOWERs at the side walls)
                    double ty = lineY(py, px, col[c]);
                    if (Math.abs(ty - py) > 1e-9) {
                        out.add(new Stop(px, ty, "to the next column", false));
                    }
                    out.add(new Stop(col[c], ty, "to column " + (c + 1), false));
                }
                out.add(new Stop(col[c], y, "tile C" + (c + 1) + " R" + (r + 1), true));
                px = col[c];
                py = y;
            }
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
