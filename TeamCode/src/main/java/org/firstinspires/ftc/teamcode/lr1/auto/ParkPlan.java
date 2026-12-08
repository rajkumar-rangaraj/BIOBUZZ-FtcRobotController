package org.firstinspires.ftc.teamcode.lr1.auto;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.lr1.localization.StartPoses;

import java.util.ArrayList;
import java.util.List;

/**
 * Routes for the LR1 parking AUTOs (pure Java, AutoField frame: origin field centre, inches, RED written, BLUE = RED
 * turned 180 deg). LEAVE = no longer touching the wall at the end of AUTO; PARK = at least partly in our LOADING ZONE
 * (manual 10.5). Slots A (corner end) and B (FLOWER end) let both ALLIANCE robots park in the zone.
 *
 * Leg 0 always backs the robot STRAIGHT out from the wall it starts on (same heading), so POLLEN placed against the
 * wall beside the robot are never pushed. The rest drives out to {@link AutoField#LANE_X} (between the HIVE and a
 * partner parked in the other slot), along it and straight into the slot, intake toward our alliance wall,
 * {@link #PARK_WALL_GAP_IN} off it (so LEAVE still counts).
 */
public final class ParkPlan {
    private ParkPlan() {
    }

    public enum Mode {
        PARK_ONLY("PARK: wait, leave the wall, park"),
        LEAVE_BALLS("LEAVE BALLS: back away from the preloads at once, wait, park");

        public final String label;

        Mode(String label) {
            this.label = label;
        }
    }

    /** straight out from the start wall (leg 0) */
    public static final double BACK_OFF_IN = 12.0;
    /** intake bumper to our alliance wall when parked: off the wall for LEAVE, with room for a 1-2 in pose error */
    public static final double PARK_WALL_GAP_IN = 3.0;
    /** the driver's wait is clamped to this so the drive to the slot (~3-5 s) still fits in the 30 s AUTO */
    public static final double MAX_WAIT_S = 20.0;
    public static final double DEFAULT_WAIT_PARK_S = 0.0, DEFAULT_WAIT_LEAVE_S = 15.0;

    /** LR1: intake bumper to the Pinpoint tracking centre (the same number the TeleOp start pose uses) */
    public static final double FRONT_IN = StartPoses.FRONT_TO_TRACKING_IN;

    public static double clampWait(double s) {
        return Math.max(0.0, Math.min(MAX_WAIT_S, s));
    }

    /** signed turn from one heading to another, the short way, in (-pi, pi] */
    public static double shortTurnRad(double fromRad, double toRad) {
        double d = (toRad - fromRad) % (2 * Math.PI);
        if (d > Math.PI) {
            d -= 2 * Math.PI;
        } else if (d <= -Math.PI) {
            d += 2 * Math.PI;
        }
        return d;
    }

    /**
     * 8 Dec bug bash (BB05 #1): the tape mark and the intake direction of a start, for the INIT screen. A wrong start
     * sends the route through the HIVE, so the crew must pick it explicitly at EVERY INIT (null = not confirmed).
     */
    public static String startMark(AutoField.Start s) {
        if (s == null) {
            return "NOT CONFIRMED - D-pad LEFT = CELL WALL, D-pad RIGHT = ALLIANCE WALL (will not drive until chosen)";
        }
        return s == AutoField.Start.CELL_WALL
                ? "CELL WALL: tape mark on the side wall in front of our up CELL - intake bumper ON that wall, intake "
                + "toward the CELL wall"
                : "ALLIANCE WALL: tape mark on our alliance wall, midway between the FLOWER and the LOADING ZONE - "
                + "intake bumper ON our alliance wall, intake toward our alliance wall";
    }

    /** the INIT choice of the D-pad: LEFT = CELL WALL, RIGHT = ALLIANCE WALL, else unchanged (null = unconfirmed) */
    public static AutoField.Start chooseStart(AutoField.Start current, boolean left, boolean right) {
        if (left && !right) {
            return AutoField.Start.CELL_WALL;
        }
        if (right && !left) {
            return AutoField.Start.ALLIANCE_WALL;
        }
        return current;
    }

    /**
     * LEAVE BALLS preload setup (8 Dec bug bash BB05 #5 / BB06 #1, G304.G): all FOUR preloads on the floor, each one
     * TOUCHING the robot, all fully on our own alliance side - a row along the wall gives only one contact per side.
     */
    public static final String[] LEAVE_BALLS_SETUP = {
            "Preloads (G304.G): all 4 POLLEN on the floor, EACH ONE TOUCHING the robot,",
            "all 4 fully on OUR alliance side - e.g. 2 along each side of the robot, out from the wall;",
            "none in front of the intake (the robot backs straight out from the wall)"
    };

    public static double defaultWait(Mode m) {
        return m == Mode.LEAVE_BALLS ? DEFAULT_WAIT_LEAVE_S : DEFAULT_WAIT_PARK_S;
    }

    /** start pose (RED written, mirrored for BLUE): intake bumper against the wall */
    public static AutoField.Pose start(AutoField.Alliance a, AutoField.Start s) {
        if (s == AutoField.Start.CELL_WALL) {
            return AutoAim.start(a);   // StartPoses: the TeleOp's START reset uses the same pose
        }
        return new AutoField.Pose(-AutoField.WALL_IN + FRONT_IN, 0.0, AutoField.FACE_ALLIANCE_WALL).forAlliance(a);
    }

    public static AutoField.Pose park(AutoField.Alliance a, AutoField.Slot slot) {
        double y = slot == AutoField.Slot.A ? AutoField.SLOT_A_Y : AutoField.SLOT_B_Y;
        return new AutoField.Pose(-AutoField.WALL_IN + FRONT_IN + PARK_WALL_GAP_IN, y, AutoField.FACE_ALLIANCE_WALL)
                .forAlliance(a);
    }

    /** leg 0 = the straight back-off, then the route to the slot (the last pose is the park pose) */
    public static List<AutoField.Pose> legs(AutoField.Alliance a, AutoField.Start s, AutoField.Slot slot) {
        AutoField.Pose st = start(AutoField.Alliance.RED, s);
        AutoField.Pose park = park(AutoField.Alliance.RED, slot);
        double h = Math.toRadians(st.headingDeg);
        // the intake faces the wall: backing off = moving opposite to the heading
        AutoField.Pose back = new AutoField.Pose(st.x - BACK_OFF_IN * Math.cos(h), st.y - BACK_OFF_IN * Math.sin(h),
                st.headingDeg);
        List<AutoField.Pose> red = new ArrayList<>();
        red.add(back);
        // out to the lane (turning to face our wall), along the lane past the HIVE and a partner parked in the other
        // slot, then straight in to the slot
        red.add(new AutoField.Pose(AutoField.LANE_X, back.y, AutoField.FACE_ALLIANCE_WALL));
        red.add(new AutoField.Pose(AutoField.LANE_X, park.y, AutoField.FACE_ALLIANCE_WALL));
        red.add(park);
        List<AutoField.Pose> out = new ArrayList<>();
        for (AutoField.Pose p : red) {
            out.add(p.forAlliance(a));
        }
        return out;
    }
}
