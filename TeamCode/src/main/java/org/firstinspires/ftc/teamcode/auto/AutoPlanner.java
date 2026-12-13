package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.AutoField.*;

import org.firstinspires.ftc.teamcode.fieldtour.FieldMap;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * The AUTO routes (RED frame, see {@link AutoField}), their time estimates, the park deadline and a footprint check.
 * No FTC SDK dependency: laptop-tested in AutoPlannerTest.
 *
 * Plan: [start] -> SHOT (fire the 4 pre-loads) -> GARDEN sweep (intake the 4 POLLEN) -> [stretch: back to SHOT, fire]
 * -> PARK in slot A or B, intake toward the HIVE (TeleOp's field-centric start). Parking always wins: every step is
 * skipped or cut short so the park starts by
 * {@link #parkStartSec}.
 */
public final class AutoPlanner {
    private AutoPlanner() {
    }

    public static final double MATCH_SEC = 30.0;
    /**
     * The park should be finished this long before the end of AUTO (by the estimate). Parks took 0.80-0.90 x the estimate
     * on a good battery (13-14 Nov) but up to 1.22 x at ~10.3 V under load (13 Nov 21:50): from the corner (estimate
     * ~5.8 s) a park started at the deadline then ends ~1.3 s late, so 2 s (was 1 s: past the 29.7 s stop).
     */
    public static final double PARK_MARGIN_SEC = 2.0;
    /** Pedro Foresight forward top speed (pedro.Constants, AutoTune 4 Nov), in/s. */
    public static final double TOP_SPEED_IN_PER_SEC = 61.4;
    /**
     * Average speed over a leg as a fraction of the commanded path speed (speed-up and slow-down included). Fitted to 7
     * BLUE runs on 9 Nov: lane 97.6 in at 0.7 took 3.9 s, sweep 24.5 in at 0.25 took 2.9 s, line-up 0.95 s, park leg 0.9 s.
     */
    public static final double SPEED_EFFICIENCY = 0.6;
    /** Per leg: settle at the end. */
    public static final double LEG_OVERHEAD_SEC = 0.4;
    /** A turn of 90 deg adds half of this on top of the drive time (the robot turns while it drives). */
    public static final double TURN_SEC_PER_90 = 0.5;

    /** Path speeds as a fraction of top speed (Pedro maxPathSpeed). */
    public static final double SPEED_SHOT = 0.30;
    public static final double SPEED_TRANSIT = 0.60;
    /** GARDEN: quick to just before the first POLLEN, then slow through the line so the intake grabs them. */
    public static final double SPEED_SWEEP_APPROACH = 0.40;
    public static final double SPEED_SWEEP = 0.15;
    /** Back and forth at the GARDEN corner (GARDEN_WIGGLE_IN), intake on. */
    public static final double SPEED_WIGGLE = 0.25;
    public static final double SPEED_PARK = 0.70;
    /**
     * GARDEN volley plan (INIT Circle/B, off by default) only: the drive back from the GARDEN corner. The default plan
     * never uses these, so its proven speeds stay as they were. BACK TURN crosses open floor on our side (no partner
     * there, the HIVE frame 15+ in away in y): 0.75 instead of SPEED_TRANSIT 0.60. The leg into the shot spot ends 2 in
     * off the audience wall, so it is raised only to 0.45 (SPEED_SHOT 0.30 is for the 2 in from the start).
     */
    public static final double SPEED_RETURN = 0.75;
    public static final double SPEED_SHOT_RETURN = 0.45;
    /** Slot A only: speed while passing beside slot B, where the partner may already be parked. */
    public static final double SPEED_PASS = 0.30;
    /** The slow pass starts/ends this far before/after our robot is level with a robot in slot B. */
    public static final double PASS_MARGIN_IN = 3.0;

    /** Margins of the footprint check. */
    public static final double HIVE_MARGIN_IN = 2.0;
    public static final double FLOWER_MARGIN_IN = 1.0;
    public static final double PARTNER_MARGIN_IN = 1.5;
    public static final double OWN_SIDE_MARGIN_IN = 0.5;
    public static final double WALL_TOLERANCE_IN = 0.05;

    /** Lane used from the ALLIANCE-wall start to the shot spot (no partner is parked yet: more room from the HIVE). */
    public static final double TRANSIT_X = -42.0;
    /** Past the lane and this close to the slot's y: drive straight into the slot (no trip back to the lane). */
    public static final double FINAL_APPROACH_HALF_Y_IN = 3.0;
    /** PARK counts once this much of the robot is inside the LOADING ZONE (both directions). */
    public static final double PARKED_MIN_OVERLAP_IN = 2.0;

    /**
     * True when the robot already overlaps our LOADING ZONE by PARKED_MIN_OVERLAP_IN (PARK would score): its real
     * footprint against the zone made that much smaller on its inner sides. Not its bounding box: turned (e.g. 9 in short
     * of slot B at 165 deg, GPT review 14 Nov) the box reached into the zone while no part of the robot did.
     */
    public static boolean partlyInZone(Pose p) {
        double x0 = -WALL_IN - 2 * HALF_LENGTH_IN, x1 = ZONE_INNER_X - PARKED_MIN_OVERLAP_IN;   // no outer limit: the wall
        double y0 = ZONE_Y_MIN + PARKED_MIN_OVERLAP_IN, y1 = ZONE_Y_MAX - PARKED_MIN_OVERLAP_IN;
        return overlapsBox(corners(p), (x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2);
    }

    public enum Action { DRIVE, INTAKE }

    public static final class Leg {
        public final String label;
        public final Pose to;
        /** Where the robot really stops: {@link #to} itself, or the wall in front of it on a leg into a wall. */
        public final Pose stop;
        public final double speed;
        public final Action action;
        /**
         * The heading turns only between these distances before {@link #to} (as the path goes; the op mode builds a
         * Pedro piecewise heading from them, so a path started again from where the robot is turns at the same places).
         * Default: from the start of the path to its end, as Pedro's linear().
         */
        public final double turnStartIn, turnEndIn;

        public Leg(String label, Pose to, double speed, Action action) {
            this(label, to, to, speed, action);
        }

        /** A leg into a wall: it aims at {@code to} beyond the wall, the wall stops the robot at {@code stop}. */
        public Leg(String label, Pose to, Pose stop, double speed, Action action) {
            this(label, to, stop, speed, action, Double.POSITIVE_INFINITY, 0);
        }

        private Leg(String label, Pose to, Pose stop, double speed, Action action, double turnStartIn,
                    double turnEndIn) {
            this.label = label;
            this.to = to;
            this.stop = stop;
            this.speed = speed;
            this.action = action;
            this.turnStartIn = turnStartIn;
            this.turnEndIn = turnEndIn;
        }

        /** Staying still at the end of this leg means the robot has reached the wall, not that it is blocked. */
        public boolean intoWall() {
            return stop != to;
        }

        /**
         * On a path of this length to {@link #to}: {start, end} of the turn as fractions of the path. A path too short
         * for the window (started again past it) turns over all of it.
         */
        public double[] turnWindow(double lengthIn) {
            if (lengthIn < 1e-6) {
                return new double[]{0, 1};
            }
            double t0 = clamp01(1 - turnStartIn / lengthIn), t1 = clamp01(1 - turnEndIn / lengthIn);
            return t1 - t0 < MIN_TURN_FRACTION ? new double[]{0, 1} : new double[]{t0, t1};
        }

        @Override
        public String toString() {
            return label + " -> " + to;
        }
    }

    private static Leg leg(String label, double x, double y, double h, double speed) {
        return new Leg(label, new Pose(x, y, h), speed, Action.DRIVE);
    }

    // ---------------- Routes (RED) ----------------

    public static List<Leg> toShot(Start start) {
        if (start == Start.CELL_WALL) {
            return Arrays.asList(new Leg("SHOT SPOT", SHOT, SPEED_SHOT, Action.DRIVE));
        }
        return Arrays.asList(
                leg("OFF WALL", TRANSIT_X, START_ALLIANCE_WALL.y, FACE_ALLIANCE_WALL, SPEED_TRANSIT),
                leg("LANE", TRANSIT_X, TURN_Y, FACE_ALLIANCE_WALL, SPEED_TRANSIT),
                leg("TURN", CELL_X, TURN_Y, FACE_AUDIENCE, SPEED_TRANSIT),
                new Leg("SHOT SPOT", SHOT, SPEED_SHOT, Action.DRIVE));
    }

    /** From the shot spot: back off and turn, line up on the wall, sweep the 4 POLLEN with the intake on, into the wall. */
    public static List<Leg> toGarden() {
        return Arrays.asList(
                new Leg("GARDEN TURN", GARDEN_TURN, SPEED_TRANSIT, Action.DRIVE),
                leg("GARDEN LINE-UP", GARDEN_SWEEP_START_X, GARDEN_LANE_Y, FACE_ALLIANCE_WALL, SPEED_TRANSIT),
                // Side touching the wall: a plain stop normally, but a pose 1-2 in off can put it just past the wall, so
                // the wall may also end it (a separate stop Pose = an into-the-wall leg; review 12 Dec: else BLOCKED)
                new Leg("GARDEN APPROACH", new Pose(GARDEN_SWEEP_SLOW_X, GARDEN_WALL_LANE_Y, FACE_ALLIANCE_WALL),
                        new Pose(GARDEN_SWEEP_SLOW_X, GARDEN_WALL_LANE_Y, FACE_ALLIANCE_WALL),
                        SPEED_SWEEP_APPROACH, Action.INTAKE),
                new Leg("GARDEN SWEEP", new Pose(GARDEN_SWEEP_END_X, GARDEN_SWEEP_LANE_Y, FACE_ALLIANCE_WALL),
                        gardenCorner(), SPEED_SWEEP, Action.INTAKE));
    }

    /** Intake bumper against the RED wall at the GARDEN corner, side against the audience wall. */
    public static Pose gardenCorner() {
        return new Pose(GARDEN_CORNER_X, GARDEN_WALL_LANE_Y, FACE_ALLIANCE_WALL);
    }

    /**
     * At the GARDEN corner, from where the robot is now ({@code at}, RED frame): back GARDEN_WIGGLE_IN along the wall from
     * there, then push in to the wall again. The op mode repeats it while the intake runs at the corner, so a POLLEN
     * pressed against the wall gets room to roll into the intake. The back-off is measured from where the robot really
     * stopped (the wall or a POLLEN), not from where it thinks the wall is, and never leaves the part of the lane the
     * sweep already crossed.
     */
    public static List<Leg> gardenWiggle(Pose at) {
        double outX = Math.min(Math.max(at.x, GARDEN_SWEEP_END_X) + GARDEN_WIGGLE_IN, GARDEN_SWEEP_SLOW_X);
        return Arrays.asList(
                new Leg("GARDEN WIGGLE OUT", new Pose(outX, GARDEN_WALL_LANE_Y, FACE_ALLIANCE_WALL), SPEED_WIGGLE,
                        Action.INTAKE),
                new Leg("GARDEN WIGGLE IN", new Pose(GARDEN_SWEEP_END_X, GARDEN_SWEEP_LANE_Y, FACE_ALLIANCE_WALL),
                        gardenCorner(), SPEED_WIGGLE, Action.INTAKE));
    }

    /** End of the GARDEN sweep back to the shot spot (stretch); the intake keeps pulling the POLLEN in on the way. */
    public static List<Leg> gardenToShot() {
        return Arrays.asList(
                new Leg("BACK TURN", GARDEN_TURN, SPEED_RETURN, Action.INTAKE),
                new Leg("SHOT SPOT", SHOT, SPEED_SHOT_RETURN, Action.DRIVE));
    }

    // ---------------- GARDEN volley plan (stretch) ----------------

    /**
     * Stretch: the drive back is only started when at least this much is left at the shot spot before the park start:
     * camera aim (0.3-1.5 s when the CELL is in view, 14-15 Nov logs) + AUTO_FIRE_SETTLE_SEC 0.5 + ~1 s for the first
     * POLLEN. The volley itself is cut at the park start, so this only decides whether going back is worth it.
     */
    public static final double STRETCH_MIN_FIRE_SEC = 3.0;
    /**
     * Stretch: at most this long at the GARDEN corner (intake on, back and forth) instead of the default plan's 4 s, and
     * shorter when the second volley would not fit otherwise (see {@link #stretchWiggleEndSec}).
     */
    public static final double STRETCH_DWELL_SEC = 1.5;
    /**
     * GARDEN volley plan only: its park starts this much earlier than the plain park start (the return and the volley
     * end by then), so a block on the park still ends inside AUTO. 14 Nov 15:33: a block on TO LANE made the park B
     * take 7.84 s (logged p90 5.25): from parkStartSec(SHOT) 21.97 it would end at 29.8 s, past the 29.7 s stop; with
     * this reserve at 28.8 s.
     */
    public static final double STRETCH_PARK_RESERVE_SEC = 1.0;

    /**
     * The GARDEN volley plan runs only with slot B. Slot A's park (slow pass beside B) takes ~10 s, so its return would
     * leave no real volley and push the park toward the end: slot A always runs the default plan.
     */
    public static boolean stretchAllowed(Slot slot) {
        return slot == Slot.B;
    }

    /** GARDEN volley plan: the return and the volley end, and the park starts, by this time (from {@code from}). */
    public static double stretchEndSec(Pose from, Slot slot, double userDeadlineSec) {
        return parkStartSec(from, slot, userDeadlineSec) - STRETCH_PARK_RESERVE_SEC;
    }

    /**
     * Latest match time to leave {@code from} (the GARDEN corner) for the shot spot and still have STRETCH_MIN_FIRE_SEC
     * there before {@link #stretchEndSec} at the shot spot. Same test as {@link #stretchFits}. -Infinity for slot A.
     */
    public static double stretchReturnBySec(Pose from, Slot slot, double userDeadlineSec) {
        if (!stretchAllowed(slot)) {
            return Double.NEGATIVE_INFINITY;
        }
        List<Leg> back = gardenToShot();
        return stretchEndSec(end(from, back), slot, userDeadlineSec) - estimateSec(from, back) - STRETCH_MIN_FIRE_SEC;
    }

    /** May the robot at {@code from} still go back and fire (the op mode's check right before the return)? */
    public static boolean stretchFits(double nowSec, Pose from, Slot slot, double userDeadlineSec) {
        return nowSec <= stretchReturnBySec(from, slot, userDeadlineSec);
    }

    /**
     * Stretch, at the end of the GARDEN sweep ({@code nowSec}, at {@code from}): until when to stay at the corner, or NaN
     * when the second volley can't fit any more (then the default plan goes on: the full corner dwell, then park).
     * The corner dwell is cut to whatever still leaves time to go back and fire (it may be 0).
     */
    public static double stretchWiggleEndSec(double nowSec, Pose from, Slot slot, double userDeadlineSec) {
        double by = stretchReturnBySec(from, slot, userDeadlineSec);
        if (!(nowSec <= by)) {                                  // also slot A (-Infinity)
            return Double.NaN;
        }
        return Math.max(nowSec, Math.min(nowSec + STRETCH_DWELL_SEC, by - STRETCH_CUSHION_SEC));
    }

    /** The corner dwell ends this long before the return-by time: the pose after it (pushed in, off the lane) differs. */
    public static final double STRETCH_CUSHION_SEC = 0.25;

    /**
     * From anywhere on our side: to the lane, along the lane to the slot's level, into the slot, ending with the intake
     * toward the HIVE (FACE_HIVE). The robot faces the RED wall or the audience wall on the way there, so the park turns
     * up to 180 deg: on TO LANE, once the robot is clear of the walls (from the GARDEN / the shot spot that is the open
     * floor at the audience end of the lane: no partner, the HIVE frame 13+ in away). Where the lane point is beside the
     * HIVE (no room to spin there), the turn is on the PARK leg, between the HIVE side and the wall, before the zone.
     * The route is checked with {@link #routeProblem} (review 12 Dec): if the plain one fails, first TURN OUT toward the
     * lane, turning only where it could spin; else a turn on the spot here (TURN_HERE) if it could spin here; else the
     * park keeping the heading (no turn); else (the pose itself in a tight place, e.g. the HIVE margin) a short BACK OFF
     * at the current heading to where one of those passes. If none passes, or the pose has
     * a corner a little past a wall (pose error), the plain park, unchecked: the proven behaviour, never a hold.
     */
    public static List<Leg> park(Pose from, Slot slot) {
        List<Leg> legs = parkLegs(from, slot, Double.NaN);
        String startProblem = footprintProblem(from, slot.other());
        if ((startProblem != null && startProblem.startsWith("outside the field"))
                || routeProblem(from, legs, slot.other()) == null) {
            // clear; or the pose itself has a corner a little past a wall (pose error), so nothing could be checked from
            // it and the plain park is the best guess
            return legs;
        }
        List<Leg> checked = checkedPark(from, slot);
        if (checked != null) {
            return checked;
        }
        // review 12 Dec: e.g. the pose itself inside the HIVE margin: a short BACK OFF at the current heading first
        // (robot back / left / right / forward, 3 then 6 in), to where a checked park exists
        Slot partner = slot.other();
        String startKind = startProblem == null ? null : problemKind(startProblem);
        double h = Math.toRadians(from.headingDeg);
        double[][] dirs = {{-Math.cos(h), -Math.sin(h)}, {-Math.sin(h), Math.cos(h)}, {Math.sin(h), -Math.cos(h)},
                {Math.cos(h), Math.sin(h)}};
        for (double d : RETREAT_IN) {
            for (double[] u : dirs) {
                Pose q = new Pose(from.x + d * u[0], from.y + d * u[1], from.headingDeg);
                if (footprintProblem(q, partner) != null || !retreatClear(from, q, partner, startKind)) {
                    continue;
                }
                List<Leg> after = checkedPark(q, slot);
                if (after != null) {
                    List<Leg> out = new ArrayList<>();
                    out.add(new Leg(BACK_OFF, q, SPEED_PARK, Action.DRIVE));
                    out.addAll(after);
                    return out;
                }
            }
        }
        // nothing passes the check: the plain park (the proven behaviour before it; the op mode logs
        // "PARK (no checked route)")
        return legs;
    }

    /** A short move at the current heading out of a tight place before the park (see {@link #park}). */
    public static final String BACK_OFF = "BACK OFF";
    static final double[] RETREAT_IN = {3.0, 6.0};

    /**
     * The park from {@code from} that passes {@link #routeProblem}: the plain one; else TURN OUT toward the lane,
     * turning only where it could spin; else a turn on the spot (TURN_HERE) if it could spin here; else the park keeping
     * the heading (the op mode logs "PARK without the turn (no room)"). Null when none passes.
     */
    private static List<Leg> checkedPark(Pose from, Slot slot) {
        List<Leg> legs = parkLegs(from, slot, Double.NaN);
        if (routeProblem(from, legs, slot.other()) == null) {
            return legs;
        }
        // spinClear here proves only a turn on the spot, not one spread over a drive toward a wall (review 12 Dec)
        Leg out = turnOut(from, slot);
        if (out != null) {
            List<Leg> withRoom = new ArrayList<>();
            withRoom.add(out);
            withRoom.addAll(parkLegs(out.to, slot, Double.NaN));
            if (routeProblem(from, withRoom, slot.other()) == null) {
                return withRoom;
            }
        }
        if (spinClear(from.x, from.y, slot.other())) {          // turn on the spot here, then straight on
            Pose turned = new Pose(from.x, from.y, FACE_HIVE);
            List<Leg> here = new ArrayList<>();
            here.add(new Leg(TURN_HERE, turned, SPEED_PARK, Action.DRIVE));
            here.addAll(parkLegs(turned, slot, Double.NaN));
            if (routeProblem(from, here, slot.other()) == null) {
                return here;
            }
        }
        List<Leg> keep = parkLegs(from, slot, from.headingDeg);
        return routeProblem(from, keep, slot.other()) == null ? keep : null;
    }

    /**
     * The straight BACK OFF from {@code from} to {@code to} (same heading) meets nothing but what the start pose already
     * overlaps ({@code startKind}, e.g. the HIVE margin it is moving out of); the end pose is checked by the caller.
     */
    private static boolean retreatClear(Pose from, Pose to, Slot partner, String startKind) {
        for (int i = 1; i <= 6; i++) {
            double t = i / 6.0;
            String p = footprintProblem(new Pose(from.x + t * (to.x - from.x), from.y + t * (to.y - from.y),
                    from.headingDeg), partner);
            if (p != null && !problemKind(p).equals(startKind)) {
                return false;
            }
        }
        return true;
    }

    /** The kind of a footprint problem (its text before " at "), e.g. "hits the HIVE frame". */
    private static String problemKind(String problem) {
        int at = problem.indexOf(" at ");
        return at < 0 ? problem : problem.substring(0, at);
    }

    /** A leg that only turns, on the spot (the op mode holds the spot and turns: no Pedro path of length 0). */
    public static final String TURN_HERE = "TURN HERE";

    /**
     * From {@code from} straight toward the lane, keeping its heading until the robot could spin (spinClear), then turning
     * to FACE_HIVE over MIN_TURN_WINDOW_IN + 0.5 in. Null when there is no such room before the lane.
     */
    static Leg turnOut(Pose from, Slot slot) {
        Pose target = AutoField.slot(slot);
        boolean onTheWayIn = from.x < LANE_X - 0.5 && Math.abs(from.y - target.y) <= FINAL_APPROACH_HALF_Y_IN;
        double ly = onTheWayIn ? target.y : Math.max(TURN_Y, Math.min(-TURN_Y, from.y));
        double length = Math.hypot(LANE_X - from.x, ly - from.y);
        for (double d = 0; d <= length; d += 0.25) {
            double x = from.x + d / length * (LANE_X - from.x), y = from.y + d / length * (ly - from.y);
            if (spinClear(x, y, slot.other())) {
                double end = Math.min(length, d + MIN_TURN_WINDOW_IN + 0.5);
                Pose room = new Pose(from.x + end / length * (LANE_X - from.x), from.y + end / length * (ly - from.y),
                        FACE_HIVE);
                if (!spinClear(room.x, room.y, slot.other())) {
                    return null;
                }
                return new Leg("TURN OUT", room, room, SPEED_PARK, Action.DRIVE, end - d, 0);
            }
        }
        return null;
    }

    /** The park legs; {@code keepH} not NaN: no turn at all, every leg (and the slot) at that heading. */
    private static List<Leg> parkLegs(Pose from, Slot slot, double keepH) {
        boolean keep = !Double.isNaN(keepH);
        Pose slotPose = AutoField.slot(slot);
        Pose target = keep ? new Pose(slotPose.x, slotPose.y, keepH) : slotPose;
        Slot partner = slot.other();
        List<Leg> legs = new ArrayList<>();
        String parkLabel = "PARK " + slot.name();
        if (from.x < LANE_X - 0.5 && Math.abs(from.y - target.y) <= FINAL_APPROACH_HALF_Y_IN) {
            Leg in = keep ? null : turningLeg(parkLabel, from, target, SPEED_PARK, partner);   // already on the way in
            legs.add(in != null ? in : new Leg(parkLabel, target, SPEED_PARK, Action.DRIVE));
            return legs;
        }
        double laneY = Math.max(TURN_Y, Math.min(-TURN_Y, from.y));
        double laneH = keep ? keepH : FACE_HIVE;
        Leg toLane = keep ? leg("TO LANE", LANE_X, laneY, laneH, SPEED_PARK)
                : turningLeg("TO LANE", from, new Pose(LANE_X, laneY, FACE_HIVE), SPEED_PARK, partner);
        if (toLane == null) {                                   // no room to turn on the way: turn on the PARK leg
            laneH = FACE_ALLIANCE_WALL;
            toLane = leg("TO LANE", LANE_X, laneY, laneH, SPEED_PARK);
        }
        if (from.distanceTo(toLane.to) > 0.5 || Math.abs(normalizeDeg(from.headingDeg - laneH)) > 2) {
            legs.add(toLane);
        }
        if (slot == Slot.A) {
            // Slot A: a partner may already be parked in B. Pass beside B slowly (a block there stops us gently).
            Pose b = AutoField.slot(Slot.B);
            double passFrom = b.y - 2 * HALF_WIDTH_IN - PASS_MARGIN_IN, passTo = b.y + 2 * HALF_WIDTH_IN + PASS_MARGIN_IN;
            double y = laneY;
            if (y < passFrom - 0.5) {
                legs.add(leg("LANE", LANE_X, passFrom, laneH, SPEED_PARK));
                y = passFrom;
            }
            if (y < passTo - 0.5) {
                legs.add(leg("PASS SLOT B", LANE_X, Math.min(passTo, target.y), laneH, SPEED_PASS));
                y = Math.min(passTo, target.y);
            }
            laneY = y;
        }
        if (Math.abs(target.y - laneY) > 0.5) {
            legs.add(leg("LANE", LANE_X, target.y, laneH, SPEED_PARK));
        }
        Leg in = keep || laneH == FACE_HIVE ? null
                : turningLeg(parkLabel, new Pose(LANE_X, target.y, laneH), target, SPEED_PARK, partner);
        legs.add(in != null ? in : new Leg(parkLabel, target, SPEED_PARK, Action.DRIVE));
        return legs;
    }

    // ---------------- Turning ----------------

    /** A turn up to this big may take the whole leg (as before the turn to the HIVE: the 90 deg turns proved clear). */
    public static final double FREE_TURN_MAX_DEG = 120;
    /** A bigger turn happens only where the robot could spin on the spot: its circle this far clear of everything. */
    public static final double SPIN_MARGIN_IN = 0.5;
    /** ... over at least this much of the leg (shorter: the robot would still be turning past the clear part). */
    public static final double MIN_TURN_WINDOW_IN = 8.0;
    /** A turn window shorter than this fraction of the path: the turn takes the whole path (Pedro linear). */
    static final double MIN_TURN_FRACTION = 0.05;

    /**
     * True when the robot centred here could turn on the spot (its corners' circle, any heading) clear of the walls,
     * our side's middle line, the HIVE frame, the FLOWERs and the partner's slot (all with the footprint check margins).
     */
    public static boolean spinClear(double x, double y, Slot partnerSlot) {
        double r = Math.hypot(HALF_LENGTH_IN, HALF_WIDTH_IN) + SPIN_MARGIN_IN;
        if (Math.abs(x) > WALL_IN - r || Math.abs(y) > WALL_IN - r || x > -OWN_SIDE_MARGIN_IN - r) {
            return false;
        }
        if (boxDistance(x, y, 0, 0, HIVE_HALF_X_IN + HIVE_MARGIN_IN, HIVE_HALF_Y_IN + HIVE_MARGIN_IN) < r) {
            return false;
        }
        for (FieldMap.Place f : FieldMap.Place.values()) {
            if (f.label.startsWith("Flower") && Math.hypot(f.x - x, f.y - y) < r + FLOWER_RADIUS_IN + FLOWER_MARGIN_IN) {
                return false;
            }
        }
        if (partnerSlot != null) {
            Pose s = AutoField.slot(partnerSlot);
            return boxDistance(x, y, s.x, s.y, HALF_LENGTH_IN + PARTNER_MARGIN_IN, HALF_WIDTH_IN + PARTNER_MARGIN_IN) >= r;
        }
        return true;
    }

    /**
     * A straight leg from {@code from} to {@code to} (heading included). A turn up to FREE_TURN_MAX_DEG takes the whole
     * leg; a bigger one only the first stretch of at least MIN_TURN_WINDOW_IN where the robot could spin on the spot
     * (spinClear), so it never sweeps a corner into a wall, the HIVE frame or the partner (Pedro turns the short way,
     * either way for ~180 deg: both are clear there). Null when the leg has no such stretch.
     */
    static Leg turningLeg(String label, Pose from, Pose to, double speed, Slot partnerSlot) {
        if (Math.abs(normalizeDeg(to.headingDeg - from.headingDeg)) <= FREE_TURN_MAX_DEG) {
            return new Leg(label, to, speed, Action.DRIVE);
        }
        double length = from.distanceTo(to);
        int n = Math.max(1, (int) Math.ceil(length / 0.5));
        int runStart = -1;
        for (int i = 0; i <= n + 1; i++) {
            double t = (double) i / n;
            boolean clear = i <= n && spinClear(from.x + t * (to.x - from.x), from.y + t * (to.y - from.y), partnerSlot);
            if (clear && runStart < 0) {
                runStart = i;
            } else if (!clear && runStart >= 0) {
                double t0 = (double) runStart / n, t1 = (double) (i - 1) / n;
                if ((t1 - t0) * length >= MIN_TURN_WINDOW_IN || (t0 == 0 && t1 == 1)) {
                    return new Leg(label, to, to, speed, Action.DRIVE, length * (1 - t0), length * (1 - t1));
                }
                runStart = -1;
            }
        }
        return null;
    }

    /** Distance from a point to an axis-aligned box (half sizes hx, hy) at (bx, by); 0 inside. */
    static double boxDistance(double x, double y, double bx, double by, double hx, double hy) {
        return Math.hypot(Math.max(0, Math.abs(x - bx) - hx), Math.max(0, Math.abs(y - by) - hy));
    }

    /** The heading at fraction {@code t} of the path {@code from} -> leg end, turning {@code dh} degrees in its window. */
    static double headingAt(Pose from, Leg leg, double dh, double t) {
        double[] w = leg.turnWindow(from.distanceTo(leg.to));
        double k = t <= w[0] ? 0 : t >= w[1] ? 1 : (t - w[0]) / (w[1] - w[0]);
        return from.headingDeg + k * dh;
    }

    static double clamp01(double v) {
        return Math.max(0, Math.min(1, v));
    }

    // ---------------- Time ----------------

    /** A leg into a wall ends once the robot has stayed still this long against it (the op mode uses the same). */
    public static final double WALL_SETTLE_SEC = 1.0;
    /**
     * Still on a leg into a wall counts as AT THE WALL only this close to where the wall should stop it (pose error ~2 in,
     * a POLLEN wedged in front ~3 in). Still farther out = blocked (e.g. by a robot): the op mode stops there as on any
     * other leg, so no back and forth into whatever is in the way.
     */
    public static final double WALL_CONTACT_BAND_IN = 6.0;

    /** On a leg into a wall, is the robot ({@code at}, RED frame) close enough to the wall to be stopped by it? */
    public static boolean atWall(Pose at, Leg leg) {
        return leg.intoWall() && at.distanceTo(leg.stop) <= WALL_CONTACT_BAND_IN;
    }

    /** POLLEN radius: their centres are this far off the audience wall (CAD), touching it. */
    public static final double POLLEN_RADIUS_IN = WALL_IN + GARDEN_BALL_Y;
    /** Pose error allowed for "stopped by the POLLEN line" (the robot is often 1-2 in off where it thinks it is). */
    public static final double POLLEN_POSE_ERROR_IN = 2.0;
    /**
     * The intake front at or past this x (RED frame) on the GARDEN wall lane = touching the POLLEN line: the first
     * POLLEN's near edge, plus the pose error.
     */
    public static final double POLLEN_LINE_FRONT_X = GARDEN_BALL_X[GARDEN_BALL_X.length - 1] + POLLEN_RADIUS_IN
            + POLLEN_POSE_ERROR_IN;

    /**
     * Team, 12 Dec night: since the sweep rides the audience wall, the intake drives straight into the POLLEN line, and a
     * stop there (POLLEN pushed against the corner, ~11 in from it) was BLOCKED -> park without the corner dwell. On a
     * leg into the GARDEN corner (SWEEP, WIGGLE IN), stopped with the intake front within the POLLEN line, on the wall
     * lane and square to the RED wall = the GARDEN is reached (as AT THE WALL). Stopped before the line = still BLOCKED.
     */
    public static boolean stoppedByPollen(Pose at, Leg leg) {
        boolean cornerLeg = leg.intoWall() && leg.action == Action.INTAKE && leg.stop.distanceTo(gardenCorner()) < 0.01;
        return cornerLeg && at.x - HALF_LENGTH_IN <= POLLEN_LINE_FRONT_X
                && Math.abs(at.y - GARDEN_WALL_LANE_Y) <= POLLEN_POSE_ERROR_IN + 1.0
                && Math.abs(normalizeDeg(at.headingDeg - FACE_ALLIANCE_WALL)) <= 20;
    }

    public static double legSec(Pose from, Leg leg) {
        double drive = from.distanceTo(leg.stop) / (leg.speed * TOP_SPEED_IN_PER_SEC * SPEED_EFFICIENCY);
        double turn = Math.abs(normalizeDeg(leg.to.headingDeg - from.headingDeg)) / 90 * TURN_SEC_PER_90;
        double turnAdd = turn / 2;
        double[] w = leg.turnWindow(from.distanceTo(leg.to));
        if (w[1] - w[0] < 1) {                                  // turn on part of the leg only: it may outlast that part
            turnAdd = Math.max(turnAdd, turn - drive * (w[1] - w[0]));
        }
        return drive + turnAdd + LEG_OVERHEAD_SEC
                + (leg.intoWall() && leg.to.distanceTo(leg.stop) > 0.01 ? WALL_SETTLE_SEC : 0);   // aimed past a wall
    }

    public static double estimateSec(Pose from, List<Leg> legs) {
        double t = 0;
        Pose p = from;
        for (Leg l : legs) {
            t += legSec(p, l);
            p = l.stop;
        }
        return t;
    }

    /** Where the robot ends after the legs (the wall's stop, on a leg into a wall). */
    public static Pose end(Pose from, List<Leg> legs) {
        return legs.isEmpty() ? from : legs.get(legs.size() - 1).stop;
    }

    /** Latest match time to start parking from {@code from}: the user deadline, earlier if the drive is long. */
    public static double parkStartSec(Pose from, Slot slot, double userDeadlineSec) {
        return Math.min(userDeadlineSec, MATCH_SEC - PARK_MARGIN_SEC - estimateSec(from, park(from, slot)));
    }

    /**
     * True when, starting at {@code nowSec}, the legs plus {@code extraSec} of work at their end still leave time to
     * park from there.
     */
    public static boolean fits(double nowSec, Pose from, List<Leg> legs, double extraSec, Slot slot,
                               double userDeadlineSec) {
        double done = nowSec + estimateSec(from, legs) + extraSec;
        return done <= parkStartSec(end(from, legs), slot, userDeadlineSec);
    }

    // ---------------- Footprint check ----------------

    /** Robot corners at a pose (RED frame). */
    public static double[][] corners(Pose p) {
        double h = Math.toRadians(p.headingDeg);
        double fx = Math.cos(h), fy = Math.sin(h), sx = -fy, sy = fx;
        double[][] c = new double[4][];
        int i = 0;
        for (int a = -1; a <= 1; a += 2) {
            for (int b = -1; b <= 1; b += 2) {
                c[i++] = new double[]{p.x + a * HALF_LENGTH_IN * fx + b * HALF_WIDTH_IN * sx,
                        p.y + a * HALF_LENGTH_IN * fy + b * HALF_WIDTH_IN * sy};
            }
        }
        return c;
    }

    /** Null when the robot at {@code p} is clear of walls, the HIVE frame, FLOWERs, the BLUE side and the partner. */
    public static String footprintProblem(Pose p, Slot partnerSlot) {
        double[][] c = corners(p);
        for (double[] k : c) {
            if (Math.abs(k[0]) > WALL_IN + WALL_TOLERANCE_IN || Math.abs(k[1]) > WALL_IN + WALL_TOLERANCE_IN) {
                return "outside the field at " + p;
            }
            if (k[0] > -OWN_SIDE_MARGIN_IN) {
                return "on the opponent side at " + p;
            }
        }
        if (overlapsBox(c, 0, 0, HIVE_HALF_X_IN + HIVE_MARGIN_IN, HIVE_HALF_Y_IN + HIVE_MARGIN_IN)) {
            return "hits the HIVE frame at " + p;
        }
        for (FieldMap.Place f : FieldMap.Place.values()) {
            if (f.label.startsWith("Flower") && distanceToRobot(p, f.x, f.y) < FLOWER_RADIUS_IN + FLOWER_MARGIN_IN) {
                return "hits " + f.label + " at " + p;
            }
        }
        if (partnerSlot != null) {
            Pose s = AutoField.slot(partnerSlot);
            if (overlapsBox(c, s.x, s.y, HALF_LENGTH_IN + PARTNER_MARGIN_IN, HALF_WIDTH_IN + PARTNER_MARGIN_IN)) {
                return "hits the partner in slot " + partnerSlot + " at " + p;
            }
        }
        return null;
    }

    /**
     * Checks the robot along every leg (straight line, heading turning the short way in the leg's turn window, as the op
     * mode's Pedro path; a turn of about 180 deg both ways, as Pedro may take either). A leg into a wall is checked up to
     * where the wall stops the robot.
     */
    public static String routeProblem(Pose from, List<Leg> legs, Slot partnerSlot) {
        Pose p = from;
        for (Leg l : legs) {
            Pose to = l.stop;
            double dh = normalizeDeg(to.headingDeg - p.headingDeg);
            double[] turns = Math.abs(dh) > 170 ? new double[]{dh, dh - Math.signum(dh) * 360} : new double[]{dh};
            double length = p.distanceTo(l.to);
            int n = (int) Math.max(4, Math.ceil(Math.max(p.distanceTo(to), Math.abs(dh) / 2)));
            for (double turn : turns) {
                for (int i = 0; i <= n; i++) {
                    double t = (double) i / n;
                    double x = p.x + t * (to.x - p.x), y = p.y + t * (to.y - p.y);
                    double done = length < 1e-6 ? t : 1 - Math.hypot(l.to.x - x, l.to.y - y) / length;
                    Pose q = new Pose(x, y, headingAt(p, l, turn, done));
                    String problem = footprintProblem(q, partnerSlot);
                    if (problem != null) {
                        return l.label + ": " + problem;
                    }
                }
            }
            p = to;
        }
        return null;
    }

    /** Separating-axis test: robot corners vs an axis-aligned box (half sizes hx, hy) at (bx, by). */
    static boolean overlapsBox(double[][] c, double bx, double by, double hx, double hy) {
        double minX = Double.MAX_VALUE, maxX = -Double.MAX_VALUE, minY = Double.MAX_VALUE, maxY = -Double.MAX_VALUE;
        for (double[] k : c) {
            minX = Math.min(minX, k[0]);
            maxX = Math.max(maxX, k[0]);
            minY = Math.min(minY, k[1]);
            maxY = Math.max(maxY, k[1]);
        }
        if (maxX <= bx - hx || minX >= bx + hx || maxY <= by - hy || minY >= by + hy) {
            return false;
        }
        double[][] box = {{bx - hx, by - hy}, {bx + hx, by - hy}, {bx + hx, by + hy}, {bx - hx, by + hy}};
        for (int e = 0; e < 2; e++) {                      // the robot's two edge directions
            double ax = c[e == 0 ? 2 : 1][0] - c[0][0], ay = c[e == 0 ? 2 : 1][1] - c[0][1];
            double r0 = Double.MAX_VALUE, r1 = -Double.MAX_VALUE, b0 = Double.MAX_VALUE, b1 = -Double.MAX_VALUE;
            for (double[] k : c) {
                double d = k[0] * ax + k[1] * ay;
                r0 = Math.min(r0, d);
                r1 = Math.max(r1, d);
            }
            for (double[] k : box) {
                double d = k[0] * ax + k[1] * ay;
                b0 = Math.min(b0, d);
                b1 = Math.max(b1, d);
            }
            if (r1 <= b0 || b1 <= r0) {
                return false;
            }
        }
        return true;
    }

    /** Distance from a point to the robot rectangle (0 inside). */
    static double distanceToRobot(Pose p, double px, double py) {
        double h = Math.toRadians(p.headingDeg);
        double dx = px - p.x, dy = py - p.y;
        double along = dx * Math.cos(h) + dy * Math.sin(h);
        double side = -dx * Math.sin(h) + dy * Math.cos(h);
        double ox = Math.max(0, Math.abs(along) - HALF_LENGTH_IN);
        double oy = Math.max(0, Math.abs(side) - HALF_WIDTH_IN);
        return Math.hypot(ox, oy);
    }
}
