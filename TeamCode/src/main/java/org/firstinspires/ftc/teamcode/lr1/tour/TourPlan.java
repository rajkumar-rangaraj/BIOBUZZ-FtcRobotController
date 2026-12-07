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

    /**
     * footprint problem at a centre position (heading 0), null = clear. The walls are always checked; checkWalls =
     * false only drops the 2 in gap at OUR alliance wall (x = -WALL) for the departure and HOME legs.
     */
    public static String problem(double cx, double cy, boolean checkWalls) {
        return problem(cx, cy, 0, checkWalls);
    }

    /** footprint problem with the robot turned to {@code h} (rad, CCW, 0 = facing +x), null = clear */
    public static String problem(double cx, double cy, double h, boolean checkWalls) {
        double c = Math.cos(h), sn = Math.sin(h);
        double[] lu = {FRONT_IN, FRONT_IN, -REAR_IN, -REAR_IN}, lv = {HALF_W_IN, -HALF_W_IN, HALF_W_IN, -HALF_W_IN};
        double[] wx = new double[4], wy = new double[4];
        for (int k = 0; k < 4; k++) {
            wx[k] = cx + lu[k] * c - lv[k] * sn;
            wy[k] = cy + lu[k] * sn + lv[k] * c;
        }
        double ourWall = -WALL + (checkWalls ? WALL_GAP_IN : 0), far = WALL - WALL_GAP_IN;
        for (int k = 0; k < 4; k++) {
            if (wx[k] < ourWall - 1e-9) {
                return checkWalls ? "too close to a wall" : "into our alliance wall";
            }
            if (wx[k] > far + 1e-9 || Math.abs(wy[k]) > far + 1e-9) {
                return "too close to a wall";
            }
        }
        for (int s = -1; s <= 1; s += 2) {
            double a = s * LEG_OUTER_X, b = s * (LEG_OUTER_X - LEG_T_IN);
            double lx0 = Math.min(a, b) - LEG_GAP_IN, lx1 = Math.max(a, b) + LEG_GAP_IN;
            double ly0 = -LEG_HALF_Y - LEG_GAP_IN, ly1 = LEG_HALF_Y + LEG_GAP_IN;
            if (boxesOverlap(wx, wy, c, sn, cx, cy, lx0, lx1, ly0, ly1)) {
                return "HIVE leg";
            }
        }
        for (FieldMap.Place p : FieldMap.Place.values()) {
            if (!p.name().startsWith("FLOWER")) {
                continue;
            }
            double dx = p.x - cx, dy = p.y - cy;
            double u = dx * c + dy * sn, v = -dx * sn + dy * c;               // the FLOWER in the robot frame
            double nu = Math.max(-REAR_IN, Math.min(u, FRONT_IN)), nv = Math.max(-HALF_W_IN, Math.min(v, HALF_W_IN));
            if (Math.hypot(nu - u, nv - v) < FLOWER_R_IN + FLOWER_GAP_IN) {
                return p.label;
            }
        }
        return null;
    }

    /** separating-axis test: robot box (corners wx / wy, axes cos / sin h) vs an axis-aligned box; touching = clear */
    private static boolean boxesOverlap(double[] wx, double[] wy, double c, double sn, double cx, double cy,
                                        double bx0, double bx1, double by0, double by1) {
        double rx0 = Double.MAX_VALUE, rx1 = -Double.MAX_VALUE, ry0 = Double.MAX_VALUE, ry1 = -Double.MAX_VALUE;
        for (int k = 0; k < 4; k++) {
            rx0 = Math.min(rx0, wx[k]);
            rx1 = Math.max(rx1, wx[k]);
            ry0 = Math.min(ry0, wy[k]);
            ry1 = Math.max(ry1, wy[k]);
        }
        if (!(rx1 > bx0 && rx0 < bx1 && ry1 > by0 && ry0 < by1)) {
            return false;
        }
        double[] bx = {bx0, bx1, bx0, bx1}, by = {by0, by0, by1, by1};
        double[][] axes = {{c, sn}, {-sn, c}};
        double[][] robot = {{-REAR_IN, FRONT_IN}, {-HALF_W_IN, HALF_W_IN}};
        for (int ax = 0; ax < 2; ax++) {
            double lo = Double.MAX_VALUE, hi = -Double.MAX_VALUE;
            for (int k = 0; k < 4; k++) {
                double proj = (bx[k] - cx) * axes[ax][0] + (by[k] - cy) * axes[ax][1];
                lo = Math.min(lo, proj);
                hi = Math.max(hi, proj);
            }
            if (!(hi > robot[ax][0] && lo < robot[ax][1])) {
                return false;
            }
        }
        return true;
    }

    /**
     * null = every point of every leg is clear (sampled every 0.25 in). The first leg (off the start wall) and the
     * last (home) may come right up to our alliance wall (no 2 in gap there), never into it.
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

    /** the full 2 in wall gap counts for every leg except the first (off the start wall) and the last (home) */
    public static boolean wallsChecked(int index, int size) {
        return index != 0 && index != size - 1;
    }

    /** null = every point of the straight move (x0, y0) -> (x1, y1) at heading 0 is clear */
    public static String segmentProblem(double x0, double y0, double x1, double y1, boolean checkWalls) {
        return sweptProblem(x0, y0, 0, x1, y1, 0, checkWalls);
    }

    /**
     * null = the footprint is clear all along the straight move (x0, y0) -> (x1, y1) while the heading goes linearly
     * from h0 to h1 (as Pedro's linear heading interpolation does along a line); sampled every 0.25 in and every 1 deg.
     */
    public static String sweptProblem(double x0, double y0, double h0, double x1, double y1, double h1,
                                      boolean checkWalls) {
        int n = (int) Math.ceil(Math.max(Math.hypot(x1 - x0, y1 - y0) / 0.25,
                Math.abs(h1 - h0) / Math.toRadians(1))) + 1;
        for (int k = 0; k <= n; k++) {
            double t = (double) k / n, x = x0 + (x1 - x0) * t, y = y0 + (y1 - y0) * t, h = h0 + (h1 - h0) * t;
            String p = problem(x, y, h, checkWalls);
            if (p != null) {
                return "at (" + String.format("%.1f, %.1f, %.0f deg", x, y, Math.toDegrees(h)) + "): " + p;
            }
        }
        return null;
    }

    /** the turn the tour's follower makes from heading h to heading 0: the short way, as LR1FieldTour does */
    public static double turnToZero(double h) {
        return Math.IEEEremainder(0 - h, 2 * Math.PI);
    }

    /** a heading this close to 0 counts as "facing the HIVE" (no turn in place needed) */
    public static final double TURN_DONE_RAD = Math.toRadians(2);

    /**
     * null = the follower's move from (x, y, h) to (tx, ty) - turning h -> 0 the short way along the line - is clear.
     * Within {@link #TURN_DONE_RAD} of heading 0 it is checked at heading 0: the planner's 2 in gaps are the margin
     * for that small error, as for the planned route itself.
     */
    public static String moveProblem(double x, double y, double h, double tx, double ty, boolean checkWalls) {
        double h1 = h + turnToZero(h);
        return sweptProblem(x, y, Math.abs(turnToZero(h)) <= TURN_DONE_RAD ? h1 : h, tx, ty, h1, checkWalls);
    }

    public enum Kind { GO, TURN, BACK, BLOCKED }

    /** the next move: GO / BACK to {@code target}, TURN in place to heading 0, or BLOCKED ({@code blocked} = why) */
    public static final class Move {
        public final Kind kind;
        public final Stop target;
        public final String blocked;

        Move(Kind kind, Stop target, String blocked) {
            this.kind = kind;
            this.target = target;
            this.blocked = blocked;
        }

        public boolean recovery() {
            return kind == Kind.TURN || kind == Kind.BACK;
        }
    }

    /**
     * How to get to stop {@code i} from where the robot REALLY is (x, y, heading h in rad) - after a SHORT stop or a
     * STUCK / STOP it is not on the planned stop, and the planned route was only checked from planned stops at
     * heading 0. Every option is checked with the swept, turning footprint (the follower turns h -> 0 along the line):
     * GO straight to stop i if clear; else TURN in place to heading 0 if that is clear and needed; else BACK to the
     * planned stop i-1 if clear; else BLOCKED. A heading / position that is not a number is BLOCKED.
     */
    public static Move nextMove(List<Stop> plan, int i, double x, double y, double h) {
        Stop s = plan.get(i);
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(h)) {
            return new Move(Kind.BLOCKED, null, "the pose is not a number");
        }
        double h1 = h + turnToZero(h);
        boolean walls = wallsChecked(i, plan.size());
        String p = moveProblem(x, y, h, s.x, s.y, walls);
        if (p == null) {
            return new Move(Kind.GO, s, null);
        }
        if (Math.abs(turnToZero(h)) > TURN_DONE_RAD && sweptProblem(x, y, h, x, y, h1, walls) == null) {
            return new Move(Kind.TURN, null, null);
        }
        if (i > 0) {
            Stop back = plan.get(i - 1);
            if (moveProblem(x, y, h, back.x, back.y, wallsChecked(i - 1, plan.size())) == null) {
                return new Move(Kind.BACK, back, null);
            }
        }
        return new Move(Kind.BLOCKED, null, String.format("from (%.1f, %.1f, %.0f deg) to %s: %s", x, y,
                Math.toDegrees(h), s, p));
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
