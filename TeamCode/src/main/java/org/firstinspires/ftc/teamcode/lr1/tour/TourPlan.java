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
 * or straight sideways, from tile centre to tile centre (the robot BODY centre on the tile centre); only the 8 tiles
 * beside a FLOWER have their stop moved (along one axis, as little as needed), and a blocked straight move goes round
 * through the middle of the neighbouring tiles. Then it goes home, {@link #HOME_GAP_IN} in front of the start.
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
        return problem(cx, cy, h, checkWalls, 0);
    }

    /**
     * 9 Dec field run (BLOCKED at C2 R4, 0.08 in off a stop planned exactly on the 2 in HIVE-leg gap): the PLAN keeps
     * the full gaps; checks from the robot's REAL pose ({@link #moveProblem}, {@link #nextMove}) allow {@link
     * #EXEC_SLACK_IN} less, so a normal stopping error never blocks the tour - it still never touches anything
     */
    public static final double EXEC_SLACK_IN = 1.0;

    /** as {@link #problem(double, double, double, boolean)} with every gap reduced by {@code slack} (never below 0) */
    public static String problem(double cx, double cy, double h, boolean checkWalls, double slack) {
        double wallGap = Math.max(0, WALL_GAP_IN - slack), legGap = Math.max(0, LEG_GAP_IN - slack);
        double flowerGap = Math.max(0, FLOWER_GAP_IN - slack);
        double c = Math.cos(h), sn = Math.sin(h);
        double[] lu = {FRONT_IN, FRONT_IN, -REAR_IN, -REAR_IN}, lv = {HALF_W_IN, -HALF_W_IN, HALF_W_IN, -HALF_W_IN};
        double[] wx = new double[4], wy = new double[4];
        for (int k = 0; k < 4; k++) {
            wx[k] = cx + lu[k] * c - lv[k] * sn;
            wy[k] = cy + lu[k] * sn + lv[k] * c;
        }
        double ourWall = -WALL + (checkWalls ? wallGap : 0), far = WALL - wallGap;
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
            double lx0 = Math.min(a, b) - legGap, lx1 = Math.max(a, b) + legGap;
            double ly0 = -LEG_HALF_Y - legGap, ly1 = LEG_HALF_Y + legGap;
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
            if (Math.hypot(nu - u, nv - v) < FLOWER_R_IN + flowerGap) {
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

    /** the planned length of the leg INTO stop idx (from the previous planned stop, or the start) */
    public static double plannedLegIn(List<Stop> stops, int idx) {
        double px = idx == 0 ? startX() : stops.get(idx - 1).x, py = idx == 0 ? startY() : stops.get(idx - 1).y;
        return Math.hypot(stops.get(idx).x - px, stops.get(idx).y - py);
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
        return sweptProblem(x0, y0, h0, x1, y1, h1, checkWalls, 0);
    }

    /** as {@link #sweptProblem(double, double, double, double, double, double, boolean)} with the gaps reduced by slack */
    public static String sweptProblem(double x0, double y0, double h0, double x1, double y1, double h1,
                                      boolean checkWalls, double slack) {
        int n = (int) Math.ceil(Math.max(Math.hypot(x1 - x0, y1 - y0) / 0.25,
                Math.abs(h1 - h0) / Math.toRadians(1))) + 1;
        for (int k = 0; k <= n; k++) {
            double t = (double) k / n, x = x0 + (x1 - x0) * t, y = y0 + (y1 - y0) * t, h = h0 + (h1 - h0) * t;
            String p = problem(x, y, h, checkWalls, slack);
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
        return sweptProblem(x, y, Math.abs(turnToZero(h)) <= TURN_DONE_RAD ? h1 : h, tx, ty, h1, checkWalls, EXEC_SLACK_IN);
    }

    public enum Kind { GO, TURN, BACK, BLOCKED }

    /**
     * 9 Dec review: a stop counts as reached only if, from where the robot REALLY is, the move to stop {@code nextIdx}
     * can be driven as planned (GO, or a clear TURN first) - not only a BACK / BLOCKED
     */
    public static boolean readyFor(List<Stop> plan, int nextIdx, double x, double y, double h) {
        Move m = nextMove(plan, nextIdx, x, y, h);
        if (m.kind == Kind.GO) {
            return true;
        }
        // GPT review round 4: a clear TURN only counts if the move after it (at heading 0, from here) is clear too
        return m.kind == Kind.TURN && nextMove(plan, nextIdx, x, y, 0).kind == Kind.GO;
    }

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
        if (Math.abs(turnToZero(h)) > TURN_DONE_RAD && sweptProblem(x, y, h, x, y, h1, walls, EXEC_SLACK_IN) == null) {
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
     * The tile order {column, row} (1-based), mostly along the rows (LR1 strafes badly under Pedro at low speed). 9 Dec
     * (coach: "every block: move through the MIDDLE; the corners hit the wall or the HIVE"): the robot stops at the
     * tile CENTRE (robot body centre, not the Pinpoint point) and moves centre to centre only. Where the straight
     * centre-to-centre move is blocked - a FLOWER sits on the seam (column 1 R2/R3, column 6 R4/R5, row 1 C4/C5, row
     * 6 C2/C3) or a HIVE end leg (C2/C3 and C4/C5 in rows 3 and 4) - {@link #plan()} goes round through the middle of
     * the neighbouring tiles ("via" stops) instead of cutting along the wall or across a corner.
     */
    static final int[][] ROUTE = {
            {1, 4}, {2, 4}, {2, 3}, {1, 3}, {1, 2},
            {1, 1}, {2, 1}, {3, 1}, {4, 1}, {5, 1}, {6, 1},
            {6, 2}, {5, 2}, {5, 3}, {6, 3}, {6, 4}, {5, 4}, {5, 5}, {6, 5},
            {6, 6}, {5, 6}, {4, 6}, {3, 6}, {2, 6}, {1, 6},
            {1, 5}, {2, 5}, {3, 5}, {4, 5},
            {4, 4}, {3, 4}, {3, 3}, {4, 3},                                      // under the HIVE
            {4, 2}, {3, 2}, {2, 2}};

    /** the robot body centre is this far AHEAD of the Pinpoint tracking centre (the box is longer in front) */
    public static final double BODY_AHEAD_IN = (FRONT_IN - REAR_IN) / 2;
    /** a tile's stop may move off the centre at most this far (only the tiles beside a FLOWER need it) */
    public static final double MAX_SHIFT_IN = 6.0;

    /** the column / row of the start tile: our alliance wall (column 1), the row on the +y side of the middle */
    static final int START_COL = 1, START_ROW = 4;

    /** where the tracking centre stops for tile (c, r): the body centre on the tile centre, or the nearest clear spot */
    static double[] tileStop(int c, int r) {
        int k = (c - 1) * FieldMap.TILES + r - 1;
        if (STOPS[k] == null) {
            double x = FieldMap.tileCentreX(c) - BODY_AHEAD_IN + columnNudge(c), y = FieldMap.tileCentreY(r);
            STOPS[k] = nearestClear(x, y, c, r);
        }
        return STOPS[k].clone();
    }

    private static final double[][] STOPS = new double[FieldMap.TILES * FieldMap.TILES][];

    /** the smallest one-axis shift of (x, y) that is clear (up to {@link #MAX_SHIFT_IN}) */
    private static double[] nearestClear(double x, double y, int c, int r) {
        if (problem(x, y, true) == null) {
            return new double[]{x, y};
        }
        for (double d = 0.05; d <= MAX_SHIFT_IN + 1e-9; d += 0.05) {         // smallest shift, along one axis only
            double[][] tries = {{x, y + d}, {x, y - d}, {x + d, y}, {x - d, y}};
            for (double[] t : tries) {
                if (problem(t[0], t[1], true) == null) {
                    return t;
                }
            }
        }
        throw new IllegalStateException("no clear stop on tile C" + c + " R" + r);
    }

    /**
     * a sub-inch x nudge for a WHOLE column (C2 / C5: 0.45 in away from the HIVE end leg next to rows 3-4), so the
     * moves along that column stay straight; 0 for the others
     */
    static double columnNudge(int c) {
        double base = FieldMap.tileCentreX(c) - BODY_AHEAD_IN, nudge = 0;
        for (int r = 1; r <= FieldMap.TILES; r++) {
            double y = FieldMap.tileCentreY(r);
            if (problem(base, y, true) == null) {
                continue;
            }
            for (double d = 0.05; d <= 1.0 + 1e-9; d += 0.05) {
                if (problem(base + d, y, true) == null) {
                    nudge = Math.abs(d) > Math.abs(nudge) ? d : nudge;
                    break;
                }
                if (problem(base - d, y, true) == null) {
                    nudge = Math.abs(d) > Math.abs(nudge) ? -d : nudge;
                    break;
                }
            }
        }
        return nudge;
    }

    /**
     * an off-line offset up to this is driven as ONE slightly angled move (checked clear like every move) instead of a
     * separate short sideways line-up: on LR1 Pedro's end-of-path control can't drive a 1.5 - 2.5 in move reliably
     * (9 Dec review) - at most 2.5 in over a 23.5 in tile move, about 6 deg
     */
    public static final double SMALL_JOG_IN = 2.5;

    /**
     * the straight moves from a to b: [b] when a and b line up (or are off line by at most {@link #SMALL_JOG_IN} - a
     * separate sub-inch sideways move can't be driven accurately) and the move is clear; [corner, b] (one forward /
     * back move and one sideways move, forward first) when they don't; null when blocked
     */
    static List<double[]> legs(double[] a, double[] b) {
        List<double[]> out = new ArrayList<>();
        double ddx = Math.abs(a[0] - b[0]), ddy = Math.abs(a[1] - b[1]);
        if (Math.min(ddx, ddy) <= SMALL_JOG_IN + 1e-9 && segmentProblem(a[0], a[1], b[0], b[1], true) == null) {
            out.add(b);
            return out;
        }
        double[][] corners = {{b[0], a[1]}, {a[0], b[1]}};
        for (double[] k : corners) {
            if (segmentProblem(a[0], a[1], k[0], k[1], true) == null && segmentProblem(k[0], k[1], b[0], b[1], true) == null) {
                out.add(k);
                out.add(b);
                return out;
            }
        }
        return null;
    }

    /** the tiles (c, r) from tile a to tile b, both ends included, moving only between neighbouring tile centres */
    static List<int[]> tilePath(int[] a, int[] b) {
        int n = FieldMap.TILES;
        int[][] prev = new int[n * n][];
        boolean[] seen = new boolean[n * n];
        java.util.ArrayDeque<int[]> q = new java.util.ArrayDeque<>();
        q.add(a);
        seen[(a[0] - 1) * n + a[1] - 1] = true;
        int[][] steps = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
        while (!q.isEmpty()) {
            int[] t = q.poll();
            if (t[0] == b[0] && t[1] == b[1]) {
                List<int[]> path = new ArrayList<>();
                for (int[] k = t; k != null; k = prev[(k[0] - 1) * n + k[1] - 1]) {
                    path.add(0, k);
                }
                return path;
            }
            for (int[] s : steps) {
                int c = t[0] + s[0], r = t[1] + s[1];
                if (c < 1 || c > n || r < 1 || r > n || seen[(c - 1) * n + r - 1]) {
                    continue;
                }
                if (legs(tileStop(t[0], t[1]), tileStop(c, r)) == null) {
                    continue;
                }
                seen[(c - 1) * n + r - 1] = true;
                prev[(c - 1) * n + r - 1] = t;
                q.add(new int[]{c, r});
            }
        }
        throw new IllegalStateException("no way from tile C" + a[0] + " R" + a[1] + " to C" + b[0] + " R" + b[1]);
    }

    /** adds the moves from tile a to tile b: through the middle of any tile between them, straight legs only */
    private static void addTileToTile(List<Stop> out, int[] a, int[] b, boolean bIsVisit) {
        List<int[]> path = tilePath(a, b);
        for (int k = 1; k < path.size(); k++) {
            int[] from = path.get(k - 1), to = path.get(k);
            double[] p = tileStop(from[0], from[1]), q = tileStop(to[0], to[1]);
            List<double[]> l = legs(p, q);
            for (int j = 0; j < l.size() - 1; j++) {
                out.add(new Stop(l.get(j)[0], l.get(j)[1], "line up for C" + to[0] + " R" + to[1], false));
            }
            boolean last = k == path.size() - 1;
            out.add(new Stop(q[0], q[1], (last && bIsVisit ? "tile" : "via") + " C" + to[0] + " R" + to[1], last && bIsVisit));
        }
    }

    /**
     * the tour: straight off our wall to the middle of the start column, sideways to the middle of the start tile,
     * then the 36 tiles ({@link #ROUTE}) centre to centre, then back to the start column and home
     */
    public static List<Stop> plan() {
        List<Stop> out = new ArrayList<>();
        double[] first = tileStop(START_COL, START_ROW);
        out.add(new Stop(first[0], startY(), "off the wall", false));
        out.add(new Stop(first[0], first[1], "tile C" + START_COL + " R" + START_ROW, true));
        if (ROUTE[0][0] != START_COL || ROUTE[0][1] != START_ROW) {
            throw new IllegalStateException("the route must begin at the start tile");
        }
        for (int i = 1; i < ROUTE.length; i++) {
            addTileToTile(out, ROUTE[i - 1], ROUTE[i], true);
        }
        // home: to whichever start-column tile beside the middle of our wall (R3 / R4) is fewer tiles away, then
        // straight sideways to the middle of the wall and straight back to the start
        int[] last = ROUTE[ROUTE.length - 1], r3 = {START_COL, START_ROW - 1}, r4 = {START_COL, START_ROW};
        int[] homeTile = tilePath(last, r3).size() <= tilePath(last, r4).size() ? r3 : r4;
        addTileToTile(out, last, homeTile, false);
        double[] ht = tileStop(homeTile[0], homeTile[1]);
        List<double[]> toMiddle = legs(ht, new double[]{first[0], startY()});
        if (toMiddle == null) {
            throw new IllegalStateException("no straight way from tile C" + homeTile[0] + " R" + homeTile[1] + " to the start");
        }
        for (int j = 0; j < toMiddle.size() - 1; j++) {
            out.add(new Stop(toMiddle.get(j)[0], toMiddle.get(j)[1], "line up for the start", false));
        }
        out.add(new Stop(first[0], startY(), "in front of the start", false));
        out.add(new Stop(startX() + HOME_GAP_IN, startY(), "HOME", false));
        return out;
    }
}