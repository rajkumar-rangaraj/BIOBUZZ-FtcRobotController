package org.firstinspires.ftc.teamcode.lr1.auto;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.fieldtour.FieldMap;
import org.firstinspires.ftc.teamcode.lr1.tour.TourPlan;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Geometry + time model of the FLOWER collect (pure Java, unit tested). AutoField frame (origin field centre, inches,
 * heading deg CCW from +x, RED written once, BLUE = RED turned 180 deg about the centre).
 *
 * <p>Our FLOWER in AUTO = the one on OUR ALLIANCE WALL (RED: {@link FieldMap.Place#FLOWER_3}, column 1 on the R2/R3
 * seam, x -68.1 y -23.4; BLUE: FLOWER_4 by the mirror). Why this one: it is the nearest to both LR1 starts (CELL WALL
 * ~50 in, ALLIANCE WALL 23 in along the same wall), it is on our side and at the audience end of our wall - the
 * opposite end from the LOADING ZONE where the partner parks - and the drive from it to the PARK slot is the PARK
 * AUTO's own lane. The rear-wall FLOWER (FLOWER_1) is behind the HIVE, beside the LOADING ZONE / partner traffic and
 * ~30 in further.
 *
 * <p>Footprint = the LR1 Field Tour's (CAD start size around the Pinpoint tracking centre). Checks: the 4 walls, the
 * WHOLE HIVE A-frame (not only its legs: AUTO never drives under it), every FLOWER - our own FLOWER only {@link
 * #OWN_FLOWER_GAP_IN} (the scoop's stop face is designed to touch its ring; the body never does).
 */
public final class FlowerPlan {
    private FlowerPlan() {
    }

    public static final double FRONT_IN = TourPlan.FRONT_IN, REAR_IN = TourPlan.REAR_IN, HALF_W_IN = TourPlan.HALF_W_IN;
    public static final double WALL = FieldMap.FIELD_HALF_IN;
    public static final double WALL_GAP_IN = TourPlan.WALL_GAP_IN, HIVE_GAP_IN = TourPlan.LEG_GAP_IN;
    public static final double FLOWER_GAP_IN = TourPlan.FLOWER_GAP_IN, FLOWER_R_IN = TourPlan.FLOWER_R_IN;
    /** the robot BODY to its own FLOWER's ring (the scoop reaches past the bumper to it) */
    public static final double OWN_FLOWER_GAP_IN = 0.5;
    /** POLLEN radius used for the preload clearance (5 in ball). TODO(robot tune): measure a POLLEN */
    public static final double POLLEN_R_IN = 2.5;

    /**
     * Pinpoint tracking centre to the FLOWER's wall, robot square to it: the DEPLOY STATION (scoop swings down here,
     * clear of the FLOWER) and CONTACT (the scoop's stop face on the FLOWER's lower ring). BioBuzzBot2 SOFTWARE_PLAN
     * "FLOWER pickup" / TEST_PLAN C3r: CAD centre 556 / 426 mm + the tracking centre 10.5 mm behind it (the reviewed
     * Dry Run AUTO's numbers). 11 Dec robot test: from 22.3 in the scoop landed ON the FLOWER - the station is moved
     * DEPLOY_STATION_BACK_IN further out (the creep in is that much longer). TODO(robot tune) both on a practice FLOWER.
     */
    public static final double DEPLOY_STATION_BACK_IN = 3.0;
    public static final double DEPLOY_STATION_IN = (556.0 + 10.5) / 25.4 + DEPLOY_STATION_BACK_IN;
    public static final double CONTACT_IN = (426.0 + 10.5) / 25.4;
    /** creep distance from the deploy station to contact */
    public static final double APPROACH_TO_CONTACT_IN = DEPLOY_STATION_IN - CONTACT_IN;

    public static final FieldMap.Place FLOWER_RED = FieldMap.Place.FLOWER_3;

    /** LEAVE BALLS start back-offs: CELL WALL = ParkPlan's 12 in; ALLIANCE WALL far enough that the bumper clears a
     *  preload touching the rear end of a robot side before the robot moves sideways */
    public static final double BACK_OFF_CELL_IN = 24.0;
    public static final double BACK_OFF_ALLIANCE_IN = 24.0;

    /** the AUTO estimate must have the robot parked by this (s from PLAY); the drive is cut at ParkSequencer's 28 s */
    public static final double PARK_BY_S = 27.0;
    /** leg time model (the reviewed Dry Run's, checked against the 9 Dec Field Tour): overhead + len / (share x v) */
    public static final double AVG_OF_TARGET = 0.65, LEG_OVERHEAD_S = 0.5, TURN_EST_DEG_S = 180.0;
    public static final double V_FORWARD_IN_S = 77.17;
    /** Pedro maxPathSpeed of every AUTO leg: the PARK AUTOs' proven 0.6 */
    public static final double DRIVE_SPEED = 0.8;   // 11 Dec coach: faster than the PARK AUTOs' 0.6 (Pedro legs only)

    public static FieldMap.Place flower(AutoField.Alliance a) {
        return a == AutoField.Alliance.RED ? FLOWER_RED : mirror(FLOWER_RED);
    }

    /** the same FLOWER for the other ALLIANCE (180 deg about the field centre) */
    public static FieldMap.Place mirror(FieldMap.Place p) {
        for (FieldMap.Place q : FieldMap.Place.values()) {
            if (Math.abs(q.x + p.x) < 1e-9 && Math.abs(q.y + p.y) < 1e-9) {
                return q;
            }
        }
        throw new IllegalArgumentException("no mirror of " + p);
    }

    /**
     * The deploy station in front of any FLOWER (robot square to the FLOWER's wall, centred on it, facing it). Used by
     * the AUTO (our FLOWER) and the tests (every FLOWER).
     */
    public static AutoField.Pose station(FieldMap.Place f) {
        return stationAt(f, DEPLOY_STATION_IN);
    }

    /** the pose with the tracking centre {@code fromWallIn} off the FLOWER's wall, facing that wall */
    public static AutoField.Pose stationAt(FieldMap.Place f, double fromWallIn) {
        if (Math.abs(f.x) > Math.abs(f.y)) {                 // on a side wall x = +-WALL
            double s = Math.signum(f.x);
            return new AutoField.Pose(s * (WALL - fromWallIn), f.y, s > 0 ? 0 : 180);
        }
        double s = Math.signum(f.y);                         // on the audience / rear wall y = +-WALL
        return new AutoField.Pose(f.x, s * (WALL - fromWallIn), s > 0 ? 90 : -90);
    }

    /** our approach (deploy station) pose */
    public static AutoField.Pose approach(AutoField.Alliance a) {
        return station(flower(a));
    }

    /** leg 0 = straight back off the start wall (LEAVE BALLS: never pushes the preloads), then to the approach */
    public static List<AutoField.Pose> approachLegs(AutoField.Alliance a, AutoField.Start s) {
        AutoField.Pose st = ParkPlan.start(AutoField.Alliance.RED, s);
        AutoField.Pose ap = approach(AutoField.Alliance.RED);
        double back = s == AutoField.Start.CELL_WALL ? BACK_OFF_CELL_IN : BACK_OFF_ALLIANCE_IN;
        double h = Math.toRadians(st.headingDeg);
        AutoField.Pose b = new AutoField.Pose(st.x - back * Math.cos(h), st.y - back * Math.sin(h), st.headingDeg);
        List<AutoField.Pose> red = new ArrayList<>();
        red.add(b);
        if (s == AutoField.Start.ALLIANCE_WALL) {
            red.add(new AutoField.Pose(b.x, ap.y, b.headingDeg));     // sideways along the wall, out of the preloads
        } else if (DEPLOY_STATION_BACK_IN > 0) {
            // 11 Dec: the diagonal to the moved-back station clips the HIVE corner - go via the old (proven) station,
            // then straight back DEPLOY_STATION_BACK_IN (scoop still UP)
            AutoField.Pose old = stationAt(flower(AutoField.Alliance.RED), DEPLOY_STATION_IN - DEPLOY_STATION_BACK_IN);
            red.add(old);
        }
        red.add(ap);
        return forAlliance(red, a);
    }

    /** from the approach: out to the PARK AUTO's lane, along it, straight into the slot (ParkPlan's park pose) */
    public static List<AutoField.Pose> parkLegs(AutoField.Alliance a, AutoField.Slot slot) {
        AutoField.Pose ap = approach(AutoField.Alliance.RED);
        AutoField.Pose park = ParkPlan.park(AutoField.Alliance.RED, slot);
        List<AutoField.Pose> red = new ArrayList<>();
        red.add(new AutoField.Pose(AutoField.LANE_X, ap.y, AutoField.FACE_ALLIANCE_WALL));
        red.add(new AutoField.Pose(AutoField.LANE_X, park.y, AutoField.FACE_ALLIANCE_WALL));
        red.add(park);
        return forAlliance(red, a);
    }

    private static List<AutoField.Pose> forAlliance(List<AutoField.Pose> red, AutoField.Alliance a) {
        List<AutoField.Pose> out = new ArrayList<>();
        for (AutoField.Pose p : red) {
            out.add(p.forAlliance(a));
        }
        return out;
    }

    /** the field pose of a sequence target (forward {@code fwdIn} along the anchor heading, heading + {@code yawDeg}) */
    public static AutoField.Pose offset(AutoField.Pose anchor, double fwdIn, double yawDeg) {
        double h = Math.toRadians(anchor.headingDeg);
        return new AutoField.Pose(anchor.x + fwdIn * Math.cos(h), anchor.y + fwdIn * Math.sin(h),
                anchor.headingDeg + yawDeg);
    }

    // ---------------- footprint ----------------

    /**
     * null = clear: every corner {@code wallGap} inside the walls, the whole HIVE A-frame {@code hiveGap} away, every
     * FLOWER {@code flowerGap} away except {@code own}, which gets {@link #OWN_FLOWER_GAP_IN}.
     */
    public static String problem(double cx, double cy, double hDeg, double wallGap, double hiveGap, double flowerGap,
                                 FieldMap.Place own) {
        return problem(cx, cy, hDeg, FRONT_IN, wallGap, hiveGap, flowerGap, own);
    }

    /**
     * 11 Dec: the same with the footprint's front at {@code front} in ahead of the tracking centre (the scoop DOWN:
     * {@link #SCOOP_LAND_REACH_IN}, the robot's width)
     */
    public static String problem(double cx, double cy, double hDeg, double front, double wallGap, double hiveGap,
                                 double flowerGap, FieldMap.Place own) {
        double h = Math.toRadians(hDeg), c = Math.cos(h), sn = Math.sin(h);
        double[] lu = {front, front, -REAR_IN, -REAR_IN}, lv = {HALF_W_IN, -HALF_W_IN, HALF_W_IN, -HALF_W_IN};
        double[] wx = new double[4], wy = new double[4];
        for (int k = 0; k < 4; k++) {
            wx[k] = cx + lu[k] * c - lv[k] * sn;
            wy[k] = cy + lu[k] * sn + lv[k] * c;
            if (Math.abs(wx[k]) > WALL - wallGap + 1e-9 || Math.abs(wy[k]) > WALL - wallGap + 1e-9) {
                return "too close to a wall";
            }
        }
        double hx = AutoField.HIVE_HALF_X_IN + hiveGap, hy = AutoField.HIVE_HALF_Y_IN + hiveGap;
        if (overlapsBox(wx, wy, c, sn, cx, cy, -hx, hx, -hy, hy, front)) {
            return "HIVE frame";
        }
        for (FieldMap.Place p : FieldMap.Place.values()) {
            if (!p.name().startsWith("FLOWER")) {
                continue;
            }
            double gap = p == own ? OWN_FLOWER_GAP_IN : flowerGap;
            if (distanceToBody(cx, cy, c, sn, p.x, p.y, front) < FLOWER_R_IN + gap) {
                return p.label;
            }
        }
        return null;
    }

    /** problem() with the plan gaps */
    public static String problem(AutoField.Pose p, FieldMap.Place own) {
        return problem(p.x, p.y, p.headingDeg, WALL_GAP_IN, HIVE_GAP_IN, FLOWER_GAP_IN, own);
    }

    /** distance from a point to the robot body (0 inside) */
    public static double distanceToBody(double cx, double cy, double c, double sn, double px, double py) {
        return distanceToBody(cx, cy, c, sn, px, py, FRONT_IN);
    }

    /** the same with the front at {@code front} in (the scoop DOWN) */
    public static double distanceToBody(double cx, double cy, double c, double sn, double px, double py,
                                        double front) {
        double dx = px - cx, dy = py - cy;
        double u = dx * c + dy * sn, v = -dx * sn + dy * c;
        double nu = Math.max(-REAR_IN, Math.min(u, front)), nv = Math.max(-HALF_W_IN, Math.min(v, HALF_W_IN));
        return Math.hypot(nu - u, nv - v);
    }

    /** separating-axis test: the robot box (corners wx / wy, axes cos / sin h) vs an axis-aligned box; touching = clear */
    static boolean overlapsBox(double[] wx, double[] wy, double c, double sn, double cx, double cy,
                               double bx0, double bx1, double by0, double by1) {
        return overlapsBox(wx, wy, c, sn, cx, cy, bx0, bx1, by0, by1, FRONT_IN);
    }

    static boolean overlapsBox(double[] wx, double[] wy, double c, double sn, double cx, double cy,
                               double bx0, double bx1, double by0, double by1, double front) {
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
        double[][] robot = {{-REAR_IN, front}, {-HALF_W_IN, HALF_W_IN}};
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

    /** the heading a leg from {@code fromDeg} ends at: the target's, reached the short way (deg, unwrapped) */
    public static double endHeadingDeg(double fromDeg, double toDeg) {
        return fromDeg + Math.toDegrees(ParkPlan.shortTurnRad(Math.toRadians(fromDeg), Math.toRadians(toDeg)));
    }

    /**
     * null = the footprint is clear along the straight move with the heading turning linearly the short way (Pedro
     * line + linear heading; the creep controller turns and drives together the same way). Sampled every 0.25 in and
     * 1 deg. {@code wallGap} negative = the first leg off the start wall (may begin touching it).
     */
    public static String sweptProblem(AutoField.Pose from, AutoField.Pose to, double wallGap, FieldMap.Place own) {
        double h0 = from.headingDeg, h1 = endHeadingDeg(h0, to.headingDeg);
        int n = (int) Math.ceil(Math.max(from.distanceTo(to) / 0.25, Math.abs(h1 - h0))) + 1;
        for (int k = 0; k <= n; k++) {
            double t = (double) k / n, x = from.x + (to.x - from.x) * t, y = from.y + (to.y - from.y) * t;
            double h = h0 + (h1 - h0) * t;
            String p = problem(x, y, h, wallGap, HIVE_GAP_IN, FLOWER_GAP_IN, own);
            if (p != null) {
                return String.format(Locale.US, "at (%.1f, %.1f, %.0f deg): %s", x, y, h, p);
            }
        }
        return null;
    }

    // ---------------- time model ----------------

    /** estimated seconds of one Pedro leg at {@code speed} (fraction of top speed) */
    public static double legSeconds(AutoField.Pose from, AutoField.Pose to, double speed) {
        double turn = Math.abs(endHeadingDeg(from.headingDeg, to.headingDeg) - from.headingDeg);
        return LEG_OVERHEAD_S + from.distanceTo(to) / (AVG_OF_TARGET * speed * V_FORWARD_IN_S) + turn / TURN_EST_DEG_S;
    }

    public static double legsSeconds(AutoField.Pose from, List<AutoField.Pose> legs, double speed) {
        double s = 0;
        AutoField.Pose p = from;
        for (AutoField.Pose q : legs) {
            s += legSeconds(p, q, speed);
            p = q;
        }
        return s;
    }

    /** the drive from the approach to the slot */
    public static double parkSeconds(AutoField.Alliance a, AutoField.Slot slot) {
        return legsSeconds(approach(a), parkLegs(a, slot), DRIVE_SPEED);
    }

    /** from PLAY to the approach (the wait counts: the robot backs off at once, then waits) */
    public static double approachSeconds(AutoField.Alliance a, AutoField.Start s, double waitS) {
        List<AutoField.Pose> legs = approachLegs(a, s);
        AutoField.Pose st = ParkPlan.start(a, s);
        double back = legSeconds(st, legs.get(0), DRIVE_SPEED);
        return Math.max(back, waitS) + legsSeconds(legs.get(0), legs.subList(1, legs.size()),
                DRIVE_SPEED);
    }

    /** the whole AUTO at its worst (collect runs to its time cap) */
    public static double totalSeconds(AutoField.Alliance a, AutoField.Start s, AutoField.Slot slot, double waitS) {
        return approachSeconds(a, s, waitS) + FlowerCollect.maxSeconds() + parkSeconds(a, slot);
    }

    // ---------------- early deploy (11 Dec, coach: the scoop DOWN during the last approach leg) ----------------

    /** TODO(robot tune): the scoop may start down within this of the station, on the LAST approach leg */
    public static final double DEPLOY_EARLY_IN = 6.0;
    /** heading within this of the station's, the tracking centre within this of the station's line */
    // FlowerAutoTest: toward the LEAVE BALLS preloads of an ALLIANCE-wall start, 2 in off the line leaves the body 0.2 in
    // from them and 5 deg swings the 16 in scoop box into them -> 1 in and 2 deg keep >= 0.5 in. TODO(robot tune)
    public static final double EARLY_HEADING_DEG = 2.0, EARLY_MAX_LATERAL_IN = 1.0;
    /** TODO(robot tune): no early deploy faster than this (in/s) */
    public static final double EARLY_MAX_SPEED_IN_S = 25.0;
    /**
     * the robot (now + its stopping distance toward the FLOWER: one loop + v^2 / (2 x EARLY_BRAKE_IN_S2), the reviewed
     * Dry Run's conservative braking) never ends up more than this PAST the station while the scoop swings
     */
    public static final double EARLY_MAX_ALONG_IN = 1.0, EARLY_BRAKE_IN_S2 = 80.0, EARLY_LATENCY_S = 0.05;
    /**
     * where the deployed scoop lands, ahead of the tracking centre (in): from the old 22.3 in station it landed ON the
     * FLOWER (11 Dec), i.e. it reaches the FLOWER's ring from there - a conservative box of the robot's width (tests)
     */
    public static final double SCOOP_LAND_REACH_IN = DEPLOY_STATION_IN - DEPLOY_STATION_BACK_IN
            - (WALL - Math.abs(FLOWER_RED.x)) - FLOWER_R_IN;

    /** stopping distance toward the FLOWER from {@code vIn} in/s (0 when moving away) */
    public static double earlyStopIn(double vIn) {
        double v = Math.max(0, vIn);
        return v * EARLY_LATENCY_S + v * v / (2 * EARLY_BRAKE_IN_S2);
    }

    /**
     * The geometric / motion part of the early-deploy window (pure): null = the scoop may start down now, else why
     * not. The AUTO sequencer adds the rest (the last approach leg, localization healthy, the time budget).
     *
     * @param speedInS the robot's speed now (in/s; NaN = unknown = refused)
     * @param vAlongInS its speed toward the FLOWER along the station heading (in/s)
     */
    public static String earlyRefusal(AutoField.Pose station, AutoField.Pose here, double speedInS, double vAlongInS) {
        if (here == null) {
            return "no pose";
        }
        if (here.distanceTo(station) > DEPLOY_EARLY_IN) {
            return "not within " + (int) DEPLOY_EARLY_IN + " in";
        }
        if (Math.abs(AutoField.normalizeDeg(here.headingDeg - station.headingDeg)) > EARLY_HEADING_DEG) {
            return "heading";
        }
        double h = Math.toRadians(station.headingDeg), dx = here.x - station.x, dy = here.y - station.y;
        double along = dx * Math.cos(h) + dy * Math.sin(h), lateral = -dx * Math.sin(h) + dy * Math.cos(h);
        if (Math.abs(lateral) > EARLY_MAX_LATERAL_IN) {
            return "off the station line";
        }
        if (!(speedInS <= EARLY_MAX_SPEED_IN_S) || !Double.isFinite(vAlongInS)) {
            return "too fast / speed unknown";
        }
        if (along + earlyStopIn(vAlongInS) > EARLY_MAX_ALONG_IN) {
            return "would overshoot the station";
        }
        return null;
    }

    /**
     * review 1: checked every loop from the early DEPLOY to the arrival - null = still inside, else why not (the AUTO
     * then stops Pedro and leaves the scoop limp). Past the station by more than EARLY_MAX_ALONG_IN (now, or with the
     * stopping distance at {@code vAlongInS}; NaN = now only), off the line or off heading.
     */
    public static String earlyHoldRefusal(AutoField.Pose station, AutoField.Pose here, double vAlongInS) {
        double h = Math.toRadians(station.headingDeg), dx = here.x - station.x, dy = here.y - station.y;
        double along = dx * Math.cos(h) + dy * Math.sin(h), lateral = -dx * Math.sin(h) + dy * Math.cos(h);
        if (along > EARLY_MAX_ALONG_IN) {
            return String.format(java.util.Locale.US, "%.1f in past the station", along);
        }
        if (Double.isFinite(vAlongInS) && along + earlyStopIn(vAlongInS) > EARLY_MAX_ALONG_IN) {
            return String.format(java.util.Locale.US, "would stop %.1f in past the station",
                    along + earlyStopIn(vAlongInS));
        }
        if (Math.abs(lateral) > EARLY_MAX_LATERAL_IN) {
            return String.format(java.util.Locale.US, "%.1f in off the station line", lateral);
        }
        if (Math.abs(AutoField.normalizeDeg(here.headingDeg - station.headingDeg)) > EARLY_HEADING_DEG) {
            return "heading";
        }
        return null;
    }

    /** TODO(robot tune): time-model numbers for the saving (Pedro's deceleration near a leg end, the settle wait) */
    public static final double PEDRO_DECEL_MODEL_IN_S2 = 60.0, SETTLE_NOMINAL_S = 0.15;

    /**
     * Model of the time the early deploy saves (s): the SETTLE wait it skips + the part of the swing that overlaps the
     * end of the leg (uniform deceleration). ALLIANCE WALL: the last leg comes in toward the FLOWER, the window opens
     * at EARLY_MAX_SPEED_IN_S; CELL WALL: the last leg backs out of the old station, only its last
     * EARLY_MAX_ALONG_IN is in the window.
     */
    public static double earlySavingS(AutoField.Start s) {
        double a = PEDRO_DECEL_MODEL_IN_S2;
        double w = s == AutoField.Start.ALLIANCE_WALL
                ? Math.min(DEPLOY_EARLY_IN, EARLY_MAX_SPEED_IN_S * EARLY_MAX_SPEED_IN_S / (2 * a))
                : Math.min(EARLY_MAX_ALONG_IN, DEPLOY_STATION_BACK_IN);
        return SETTLE_NOMINAL_S + Math.min(org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.SCOOP_MOVE_S,
                Math.sqrt(2 * w / a));
    }

    /** the longest INIT wait that still parks by {@link #PARK_BY_S} (whole seconds, >= 0) */
    public static double maxWait(AutoField.Start s, AutoField.Slot slot) {
        double w = 0;
        while (w + 1 <= ParkPlan.MAX_WAIT_S && totalSeconds(AutoField.Alliance.RED, s, slot, w + 1) <= PARK_BY_S) {
            w += 1;
        }
        return w;
    }
}
