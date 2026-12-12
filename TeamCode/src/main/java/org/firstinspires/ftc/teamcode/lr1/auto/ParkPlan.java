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
 * 13 Dec (coach): the robot starts with the INTAKE FACING THE HIVE - REAR bumper on the start wall (the same tape
 * marks as before). Leg 0 drives the robot STRAIGHT FORWARD off the wall it starts on (same heading), so POLLEN placed
 * against the wall beside the robot are never pushed. The rest drives out to {@link AutoField#LANE_X} (between the
 * HIVE and a partner parked in the other slot) turning to {@link #PARK_HEADING_DEG} (intake toward the field, rear
 * toward our alliance wall: every turn is 90 deg or none, never a 180 deg spin next to the partner), along it and
 * straight BACK into the slot, rear bumper {@link #PARK_WALL_GAP_IN} off our alliance wall (so LEAVE still counts).
 *
 * The FLOWER AUTO keeps its own (unchanged) intake-on-the-wall starts and park: {@link FlowerPlan#start},
 * {@link FlowerPlan#park}.
 */
public final class ParkPlan {
    private ParkPlan() {
    }

    public enum Mode {
        PARK_ONLY("PARK: wait, leave the wall, park"),
        LEAVE_BALLS("LEAVE BALLS: drive forward away from the preloads at once, wait, park");

        public final String label;

        Mode(String label) {
            this.label = label;
        }
    }

    /**
     * straight FORWARD out from the start wall (leg 0): far enough that the rear clears a LEAVE BALLS preload touching
     * the front end of a robot side before the robot turns (as FlowerPlan's 24 in back-off). The ALLIANCE-WALL start
     * faces the lane: its forward leg ends ON the lane ({@link #offWallIn}).
     */
    public static final double OFF_WALL_IN = 24.0;
    /** rear bumper to our alliance wall when parked: off the wall for LEAVE, with room for a 1-2 in pose error */
    public static final double PARK_WALL_GAP_IN = 3.0;
    /** the driver's wait is clamped to this so the drive to the slot (~3-5 s) still fits in the 30 s AUTO */
    public static final double MAX_WAIT_S = 20.0;
    public static final double DEFAULT_WAIT_PARK_S = 0.0, DEFAULT_WAIT_LEAVE_S = 15.0;

    /** LR1: intake bumper to the Pinpoint tracking centre */
    public static final double FRONT_IN = StartPoses.FRONT_TO_TRACKING_IN;
    /** LR1: rear bumper to the Pinpoint tracking centre (the same number the TeleOp start pose uses) */
    public static final double REAR_IN = StartPoses.REAR_TO_TRACKING_IN;
    /** RED headings: ALLIANCE-WALL start (intake toward the HIVE = +x) and parked (intake toward the field) */
    public static final double ALLIANCE_START_HEADING_DEG = 0.0, PARK_HEADING_DEG = 0.0;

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
        return s == AutoField.Start.CELL_WALL ? StartPoses.INIT_TEXT
                : "ALLIANCE WALL tape mark on our alliance wall, midway between the FLOWER and the LOADING ZONE: "
                + "REAR bumper ON the wall, INTAKE toward the HIVE";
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
            "none in front of the intake (the robot drives straight FORWARD off the wall)"
    };

    public static double defaultWait(Mode m) {
        return m == Mode.LEAVE_BALLS ? DEFAULT_WAIT_LEAVE_S : DEFAULT_WAIT_PARK_S;
    }

    /** start pose (RED written, mirrored for BLUE): REAR bumper against the wall, intake toward the HIVE */
    public static AutoField.Pose start(AutoField.Alliance a, AutoField.Start s) {
        if (s == AutoField.Start.CELL_WALL) {
            return AutoAim.start(a);   // StartPoses: the TeleOp's START reset uses the same pose
        }
        return new AutoField.Pose(-AutoField.WALL_IN + REAR_IN, 0.0, ALLIANCE_START_HEADING_DEG).forAlliance(a);
    }

    /** parked: rear bumper PARK_WALL_GAP_IN off our alliance wall, intake toward the field */
    public static AutoField.Pose park(AutoField.Alliance a, AutoField.Slot slot) {
        double y = slot == AutoField.Slot.A ? AutoField.SLOT_A_Y : AutoField.SLOT_B_Y;
        return new AutoField.Pose(-AutoField.WALL_IN + REAR_IN + PARK_WALL_GAP_IN, y, PARK_HEADING_DEG).forAlliance(a);
    }

    /** length of leg 0 (in): CELL WALL {@link #OFF_WALL_IN}; ALLIANCE WALL straight on to the lane (~24.9 in) */
    public static double offWallIn(AutoField.Start s) {
        if (s == AutoField.Start.CELL_WALL) {
            return OFF_WALL_IN;
        }
        return AutoField.LANE_X - start(AutoField.Alliance.RED, s).x;
    }

    /** leg 0 = straight forward off the wall, then the route to the slot (the last pose is the park pose) */
    public static List<AutoField.Pose> legs(AutoField.Alliance a, AutoField.Start s, AutoField.Slot slot) {
        AutoField.Pose st = start(AutoField.Alliance.RED, s);
        AutoField.Pose park = park(AutoField.Alliance.RED, slot);
        double h = Math.toRadians(st.headingDeg), d = offWallIn(s);
        // the rear is on the wall: leaving it = moving along the heading (forward)
        AutoField.Pose off = new AutoField.Pose(st.x + d * Math.cos(h), st.y + d * Math.sin(h), st.headingDeg);
        List<AutoField.Pose> red = new ArrayList<>();
        red.add(off);
        // out to the lane (turning to the park heading) unless already on it, along the lane past the HIVE and a
        // partner parked in the other slot, then straight back into the slot
        if (Math.abs(off.x - AutoField.LANE_X) > 1e-6) {
            red.add(new AutoField.Pose(AutoField.LANE_X, off.y, PARK_HEADING_DEG));
        }
        red.add(new AutoField.Pose(AutoField.LANE_X, park.y, PARK_HEADING_DEG));
        red.add(park);
        List<AutoField.Pose> out = new ArrayList<>();
        for (AutoField.Pose p : red) {
            out.add(p.forAlliance(a));
        }
        return out;
    }
}