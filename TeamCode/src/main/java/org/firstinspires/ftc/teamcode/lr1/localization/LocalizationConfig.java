package org.firstinspires.ftc.teamcode.lr1.localization;

/**
 * Numbers for {@link FusedLocalizer}. Pure Java. Every value marked VERIFY is from the CAD / old-robot logs and must be
 * checked on the real robot (LR1 Localization + AprilTag Test, LOCALIZATION.md).
 *
 * Frames:
 * <ul>
 *   <li>Field = Pedro field (inches, radians CCW +) = the FieldMap / AutoField frame (origin field centre, +x toward the
 *       BLUE alliance wall, +y away from the audience) shifted by +72 in on both axes, exactly as LR1AutoBase.pedro().</li>
 *   <li>Robot = Pinpoint tracking centre (CAD robot x 0, y -10.5 mm), x FORWARD (intake), y LEFT.</li>
 *   <li>Turret angle (deg): 0 = shooter forward (over the intake) = the alignment mark since 13 Dec, +-180 = straight back, signed,
 *       + = CCW from above (VERIFY). The camera math only uses cos / sin of it: any representation works.</li>
 * </ul>
 */
public final class LocalizationConfig {
    private LocalizationConfig() {
    }

    public static final double MM = 1.0 / 25.4;
    /** Pedro field = FieldMap frame + this (both axes) */
    public static final double PEDRO_OFFSET_IN = 72.0;
    public static final double FIELD_HALF_IN = 70.5;

    // ---- camera on the turret (cad/parts.py CAM_LENS, CAM_TILT, params.py TURRET_X/Y; SOFTWARE_PLAN "Camera") ----
    /** turret axis relative to the tracking centre: CAD y -42 vs -10.5 mm -> 31.5 mm BEHIND it. VERIFY */
    public static final double TURRET_AXIS_FWD_IN = (-42.0 + 10.5) * MM;
    public static final double TURRET_AXIS_LEFT_IN = 0.0;
    /** lens in the turret frame (along the shot / left of it): CAM_LENS (-110.5, 95) mm. VERIFY */
    public static final double CAM_FWD_IN = 95.0 * MM;
    public static final double CAM_LEFT_IN = 110.5 * MM;
    /** lens height above the tiles (CAM_LENS z 315 mm). VERIFY */
    public static final double CAM_HEIGHT_IN = 315.0 * MM;
    /** optical axis pitched up (LR27 v2) */
    public static final double CAM_TILT_DEG = 25.0;
    /**
     * Portrait C270: rolled 90 deg CLOCKWISE seen from behind the camera (raw frame: floor on its RIGHT edge). The
     * frames are NOT rotated: the SDK's 640x480 C270 calibration stays valid and the roll is undone in
     * {@link CameraGeometry}. VERIFY the sign: a CELL straight ahead must give bearing ~0 in the test OpMode; if the
     * reported robot position swings the wrong way when the turret turns, use -90.
     */
    public static final double CAM_ROLL_DEG = 90.0;
    /** +1: turret angle + = CCW from above (TurretMath "CHECK on the robot"); -1 if it turns the other way. VERIFY */
    public static final double TURRET_SIGN = +1.0;

    // ---- camera stream ----
    /** the only resolution with a built-in C270 calibration in SDK 12 */
    public static final int CAM_WIDTH = 640;
    public static final int CAM_HEIGHT = 480;
    /** AprilTag decimation: 2 keeps 3.25 in tags at ~70 in (~19 px); 3 = faster, shorter range */
    public static final float DECIMATION = 2.0f;
    /** manual exposure against motion blur; 0 = leave the camera on auto. VERIFY under the venue lights */
    public static final int EXPOSURE_MS = 6;
    public static final int GAIN = 250;

    // ---- CELL openings (pose of the SDK 12 cluster = centre of the CELL opening), FieldMap frame ----
    /**
     * RED HIVE CELL openings when UP, from the old robot's Pedro AUTO logs (13-14 Nov, PpConstants CELL_A/B): place A in
     * front of the audience-wall start, place B the far one. BLUE = point mirror. VERIFY on the field (tape measure).
     * The name -> place mapping is NOT used (the practice HIVE had the names the other way round from the manual):
     * a sighting is matched to whichever of its HIVE's two places fits the current pose.
     */
    public static final double CELL_A_X = -12.5, CELL_A_Y = -17.0;
    public static final double CELL_B_X = -12.5, CELL_B_Y = 16.5;
    /** CELL opening height when UP (old robot logs: 51.4 in). VERIFY */
    public static final double CELL_UP_HEIGHT_IN = 51.4;
    /** a sighting whose height is further than this from CELL_UP_HEIGHT_IN is a DOWN CELL or a bad pose: rejected */
    public static final double CELL_HEIGHT_TOL_IN = 4.5;

    // ---- gating ----
    public static final double MIN_RANGE_IN = 12.0;
    public static final double MAX_RANGE_IN = 72.0;
    /** SDK 12 cluster detections carry no decision margin; this applies to single-tag detections only */
    public static final double MIN_DECISION_MARGIN = 20.0;
    public static final int MIN_TAGS = 1;
    public static final double MAX_ROBOT_TURN_DEG_S = 90.0;
    public static final double MAX_TURRET_DEG_S = 60.0;
    /** robot + turret: how fast the camera itself yaws */
    public static final double MAX_CAMERA_YAW_DEG_S = 90.0;
    public static final double MAX_SPEED_IN_S = 45.0;
    public static final double MAX_FRAME_AGE_S = 0.25;
    /** frame time when the SDK gives none */
    public static final double DEFAULT_LATENCY_S = 0.06;
    /** a fix further than this from the Pinpoint pose (at frame time) is an outlier ... */
    public static final double REJECT_IN = 12.0;
    /** ... unless SNAP_AFTER outliers in a row agree within AGREE_IN: then the pose snaps to them */
    public static final int SNAP_AFTER = 4;
    /** consecutive snap frames must each be at most this much newer than the previous one (s) */
    public static final double SNAP_WINDOW_S = 0.5;
    /** the robot motion at a frame's capture time is measured over this much pose history (s) */
    public static final double CAPTURE_DT_S = 0.05;
    /** a Pinpoint pose more than this outside the field walls is unhealthy (in) */
    public static final double FIELD_MARGIN_IN = 2.0;
    public static final double AGREE_IN = 4.0;
    /** share of the error removed per accepted fix (complementary filter) */
    public static final double GAIN_MULTI_TAG = 0.35;
    public static final double GAIN_ONE_TAG = 0.15;
    /** never move more than this per blended fix */
    public static final double MAX_STEP_IN = 3.0;
    /** below this the blend is not written to the Pinpoint (saves the I2C write) */
    public static final double MIN_WRITE_IN = 0.05;
    /** the other place of the HIVE must fit at least this much worse, else the sighting is ambiguous */
    public static final double PLACE_MARGIN_IN = 8.0;
    /** after a Pinpoint write: no new fix for this long (the history and the Pinpoint settle) */
    public static final double WRITE_HOLDOFF_S = 0.1;

    // ---- Pinpoint health ----
    /** a raw Pinpoint move bigger than POSE_MAX_SPEED_IN_S x dt + POSE_JUMP_MARGIN_IN = glitch (latched) */
    public static final double POSE_MAX_SPEED_IN_S = 90.0;
    public static final double POSE_JUMP_MARGIN_IN = 4.0;
    public static final double POSE_MAX_TURN_RAD_S = Math.toRadians(1000);
    /** loops after our own write where the jump check is skipped */
    public static final int WRITE_GRACE_SAMPLES = 3;
    /** Pinpoint pose history kept for latency compensation */
    public static final double HISTORY_S = 0.6;

    /** robot centres the robot can really be at: in the field, not under the HIVE frame */
    public static final double PLAUSIBLE_EDGE_IN = FIELD_HALF_IN - 7.0;
    public static final double HIVE_KEEP_OUT_X_IN = 24.75 + 6.0;
    public static final double HIVE_KEEP_OUT_Y_IN = 19.5 + 6.0;

    public static double pedro(double fieldMapCoord) {
        return fieldMapCoord + PEDRO_OFFSET_IN;
    }
}
