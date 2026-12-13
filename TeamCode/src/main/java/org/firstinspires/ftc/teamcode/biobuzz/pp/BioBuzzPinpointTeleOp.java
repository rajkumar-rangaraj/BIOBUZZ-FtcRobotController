package org.firstinspires.ftc.teamcode.biobuzz.pp;

import static org.firstinspires.ftc.teamcode.biobuzz.BioBuzzConstants.*;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.biobuzz.AimGate;
import org.firstinspires.ftc.teamcode.biobuzz.BallCounter;
import org.firstinspires.ftc.teamcode.biobuzz.BioBuzzDiag;
import org.firstinspires.ftc.teamcode.biobuzz.BioBuzzMatchState;
import org.firstinspires.ftc.teamcode.biobuzz.BioBuzzRobot;
import org.firstinspires.ftc.teamcode.biobuzz.ContinuousFire;
import org.firstinspires.ftc.teamcode.biobuzz.FieldHeading;
import org.firstinspires.ftc.teamcode.biobuzz.GrabTracker;
import org.firstinspires.ftc.teamcode.biobuzz.HiveVision;
import org.firstinspires.ftc.teamcode.biobuzz.MecanumMath;
import org.firstinspires.ftc.teamcode.biobuzz.MotionController;
import org.firstinspires.ftc.teamcode.biobuzz.Pinpoint;
import org.firstinspires.ftc.teamcode.biobuzz.PinpointInitCheck;
import org.firstinspires.ftc.teamcode.biobuzz.ShotFeeder;
import org.firstinspires.ftc.teamcode.biobuzz.ShotResults;
import org.firstinspires.ftc.teamcode.biobuzz.ShotSpeed;
import org.firstinspires.ftc.teamcode.biobuzz.TapHold;
import org.firstinspires.ftc.teamcode.biobuzz.TeleOpSettings;
import org.firstinspires.ftc.teamcode.biobuzz.WindmillFeeder;

import java.util.List;

/*
 * BIOBUZZ TeleOp PP - aims and sets the flywheel speed from the PINPOINT field pose, corrected by the HIVE AprilTags.
 * ONE gamepad. The camera TeleOp ("BioBuzz TeleOp") is unchanged: switch back to it any time.
 *
 * What is different from BioBuzz TeleOp:
 *   - The robot knows where it is (Pinpoint, every loop) and where our UP CELL is, so the flywheel is at the right speed
 *     while driving there and the aim turns onto the CELL before the camera sees it. Whenever the camera sees a CELL,
 *     the position is corrected. The flywheel table (ShotSpeed) is exactly as in BioBuzz TeleOp; its distance comes
 *     from the pose (the camera's floor distance computed from the pose) and from the camera only when the pose isn't
 *     trusted (PpConstants.DISTANCE_FROM_POSE).
 *   - RB = VOLLEY. PP_FIRE_ON_HOLD (12 Dec night, default): HOLD RB to fire, let go to stop at once (as BioBuzz
 *     TeleOp). Else one tap fires every ball, tap again to stop. B also stops it. It stops by itself when the windmill
 *     turns VOLLEY_EMPTY_POCKETS pockets with nothing in them, or on a jam (held: let go, then press again).
 *   - Each ball waits until the robot is aimed (Pinpoint heading, and the camera when it sees the CELL) and the
 *     flywheel has settled (no overshoot after the last ball). A ball held 2 s goes anyway.
 *   - The aim holds against a push (the heading lock runs every loop on the Pinpoint heading).
 *   - Faster loop: hub reads cached once per loop, IMU only at 10 Hz (backup), telemetry at 4 Hz.
 *   - If the Pinpoint fails it falls back to the camera-only aim of BioBuzz TeleOp (screen: "CAMERA ONLY").
 *
 *   Left stick            drive (robot-centric; field-centric: hold Options 1 s)
 *   Right stick X         turn - always wins over the auto aim
 *   Left bumper  (hold)   precision drive
 *   Right trigger / Left  intake IN / OUT
 *   Right bumper (HOLD)   VOLLEY while held (PP_FIRE_ON_HOLD; false: TAP on / off). CONTINUOUS_FIRE (12 Dec): once the
 *                         flywheel is ready the windmill turns
 *                         non-stop at the Tune feed power, stopping only while the aim gate holds; it stops at once
 *                         when the volley ends (RB let go)
 *   X / Square   (hold)   aim only (no firing); also the camera's shot speed again (clears a D-pad preset)
 *   Y / Triangle          FLYWHEEL on / off (12 Dec night; like Shot Table; ON at start): on = it runs at the shot
 *                         speed all the time. Off: RB still spins it up and fires once it is ready. X never spins it
 *   A / Cross             flower arm DEPLOY / STOW
 *   LB / L1      (hold)   unjam (windmill backwards) and stop the volley (13 Dec; was B). B / Circle = flywheel OFF
 *   D-pad up / down       MANUAL shot speed FAR / NEAR;  right / left: trim +/- 10
 *   LB + D-pad            what the ball did (IN / SHORT / LONG / SIDE), for the log
 *   Back / Share          save the SHOT SPOT (distance + speed; pose distance, camera if no pose) - RB / X drive to it
 *   Options               tap = the intake points AWAY from you now (sets the heading); hold 1 s = field-centric on/off
 *
 * INIT: B = RED, A = BLUE; D-pad LEFT / RIGHT = where the robot starts (AUTO's pose, CELL wall, ALLIANCE wall, or
 * "camera": the first CELL sighting places it, intake pointing AWAY from you); Y = flywheel on/off; X = aim gate;
 * LB = field-centric; Back = diagnostics log; Options = the intake points away from you now. KEEP THE ROBOT STILL
 * (the Pinpoint calibrates its gyro).
 */
@TeleOp(name = "BioBuzz TeleOp PP", group = "BioBuzz")
public class BioBuzzPinpointTeleOp extends OpMode {

    enum Start { AUTO("AUTO's last pose"), CAMERA("CAMERA: first CELL sighting places the robot (intake AWAY from you)"),
        CELL_WALL("CELL wall start (as AUTO)"), ALLIANCE_WALL("ALLIANCE wall start (as AUTO)");

        final String label;

        Start(String label) {
            this.label = label;
        }
    }

    enum Mode { POSE, HEADING_ONLY, CAMERA_ONLY }

    private BioBuzzRobot robot;
    private List<LynxModule> hubs;
    private HiveVision vision;
    private String visionError = null;
    private HiveVision.Alliance alliance = BioBuzzMatchState.alliance;
    private TeleOpSettings settings = new TeleOpSettings();
    private TeleOpSettings.Spot spot = settings.ppSpot();    // PP's own SHOT SPOT (BioBuzz TeleOp's: read only)

    private Pinpoint pinpoint;
    private final PinpointInitCheck pinpointCheck = PinpointInitCheck.standard();
    private int pinpointRecalibrations = 0;
    private double[] autoPose;
    private double driveFlipDeg = 0;                            // AUTO_HANDOFF_DRIVE_FLIP_DEG while AUTO's heading is used
    private Start start = Start.CAMERA;
    private boolean headingSetInInit = false;
    private final FieldPose pose = FieldPose.standard();
    private final CellMap cells = CellMap.standard();
    private final TagFix tagFix = TagFix.standard();
    private final HeadingLock lock = HeadingLock.standard();
    private final FlywheelSettle settle = FlywheelSettle.standard();
    private final VolleyFire volley = VolleyFire.standard();
    private FieldHeading fieldHeading;
    private final TapHold optionsButton = new TapHold(FIELD_CENTRIC_HOLD_SEC);

    private final ShotSpeed shotSpeed = ShotSpeed.standard(PP_TABLE_OFFSET_TPS);
    private WindmillFeeder feeder = ShotFeeder.standard();
    private final AimGate cameraGate = AimGate.standard();     // CAMERA_ONLY mode: exactly BioBuzz TeleOp's gate
    private boolean aimGateOn = AIM_GATE_ENABLED;
    private boolean flywheelOn = true;                          // Y: the flywheel runs (manual, as Shot Table)
    private double launcherPreset = LAUNCHER_NEAR_VELOCITY;
    private String presetName = "NEAR";
    private double launcherTrim = 0;
    private boolean lastAimX = false;
    private boolean burstStarted = false;
    private final PoseFireGate poseGate = PoseFireGate.standard();
    private boolean lastGaveWay = false;
    private final java.util.Map<HiveVision.Cell, TagFix.Result> fixResults = new java.util.EnumMap<>(HiveVision.Cell.class);
    private double camOffX = 0, camOffY = 0;                   // camera position minus pose at the last frame
    private double camAimT = -1e9;
    private double cornerHoldT = Double.NaN;                    // L3 / R3 held since (corner position reset)
    private boolean cornerDone = false;
    private Mode lastMode = null;
    private boolean lastVolley = false;
    private boolean lastDisagree = false;
    private boolean lastDisputed = false;
    private boolean spotStopped = false;
    private boolean lastSpotSpeed = false;
    private String spotWarning = null;
    private final SpeedLatch speedLatch = new SpeedLatch();
    private final RangeDisagree rangeDisagree = RangeDisagree.standard();
    private final DownVeto downVeto = new DownVeto();

    private final BallCounter ballCounter = BallCounter.forTuning();
    private final GrabTracker grabs = GrabTracker.standard();
    private final ShotResults shotResults = new ShotResults(SHOT_LABEL_WINDOW_SEC);
    private final double[] velT = new double[24], velV = new double[24];
    private int velN = 0;
    private double lastFeedingT = -1e9;
    private boolean lastUnjam = false;
    private boolean readyRumbled = false;
    private boolean endgameWarned = false;

    private BioBuzzDiag diag = new BioBuzzDiag("teleop_pp", false);
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime statusTimer = new ElapsedTime();
    private String status = "";
    private double lastTelemetryT = -1e9, lastPoseLogT = -1e9, lastImuT = -1e9, lastPinOkT = -1e9;
    private static final double PINPOINT_GRACE_SEC = 0.25;
    private int fixes = 0, outliers = 0, snaps = 0;
    private double lastResidual = Double.NaN;

    // ================================================================ INIT

    @Override
    public void init() {
        robot = new BioBuzzRobot(hardwareMap);
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {                           // one hub read per loop (BioBuzzRobot sets AUTO)
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        settings = TeleOpSettings.load();
        spot = settings.ppSpot();
        feeder = CONTINUOUS_FIRE ? ContinuousFire.fromSettings(settings)
                : ShotFeeder.fromSettings(settings).skipEmptyPockets(SHOT_SKIP_EMPTY_PAUSE, settings.feedEmptyWaitSec);
        autoPose = BioBuzzMatchState.autoPose();
        start = autoPose != null ? Start.AUTO : Start.CAMERA;
        pinpoint = Pinpoint.tryCreate(hardwareMap);
        if (pinpoint != null && autoPose == null) {
            pinpoint.reset();                                   // robot still: the gyro calibrates now
        }
        double fromAuto = BioBuzzMatchState.autoHeading();
        fieldHeading = FieldHeading.standard(Double.isNaN(fromAuto) ? 0 : fromAuto);
        try {
            vision = new HiveVision(hardwareMap);
            vision.setAimTrimDeg(settings.aimTrimDeg);
        } catch (Exception e) {
            vision = null;
            visionError = e.getMessage();
        }
        telemetry.setAutoClear(false);
    }

    @Override
    public void init_loop() {
        clearHubCache();
        if (gamepad1.bWasPressed()) {
            alliance = HiveVision.Alliance.RED;
        } else if (gamepad1.aWasPressed()) {
            alliance = HiveVision.Alliance.BLUE;
        }
        boolean startNext = gamepad1.dpadRightWasPressed(), startPrev = gamepad1.dpadLeftWasPressed();
        if (startNext || startPrev) {                           // each WasPressed() reads (and clears) its edge once
            Start[] all = Start.values();
            int step = startNext ? 1 : all.length - 1;
            do {
                start = all[(start.ordinal() + step) % all.length];
            } while (start == Start.AUTO && autoPose == null);
        }
        if (gamepad1.backWasPressed()) {
            BioBuzzMatchState.diagnostics = !BioBuzzMatchState.diagnostics;
        }
        if (gamepad1.xWasPressed()) {
            aimGateOn = !aimGateOn;
        }
        if (gamepad1.yWasPressed()) {
            flywheelOn = !flywheelOn;
        }
        if (gamepad1.leftBumperWasPressed()) {
            BioBuzzMatchState.fieldCentric = !BioBuzzMatchState.fieldCentric;
        }
        if (gamepad1.optionsWasPressed()) {
            headingSetInInit = true;                            // "intake away from me" beats AUTO's heading
            BioBuzzMatchState.clearAutoHeading();
            fieldHeading.reset();
        }
        if (pinpoint != null) {
            pinpoint.update();
            if (start != Start.AUTO && pinpointCheck.update(pinpoint.ok(), pinpoint.headingDeg(), robot.headingDeg())) {
                pinpoint.reset();                               // drifting gyro (moved while calibrating)
                pinpointRecalibrations++;
            }
        }
        if (matchTimer.seconds() - lastTelemetryT < PpConstants.TELEMETRY_PERIOD_SEC) {
            return;
        }
        lastTelemetryT = matchTimer.seconds();
        telemetry.clear();
        telemetry.addData("Alliance", "%s   (B/Circle = RED, A/Cross = BLUE)  <-- CHECK", alliance);
        telemetry.addData("Start", "%s   (D-pad LEFT/RIGHT)", start.label);
        if (start == Start.CAMERA) {
            telemetry.addData("Heading", headingSetInInit ? "set in INIT: intake AWAY from you"
                    : !Double.isNaN(BioBuzzMatchState.autoHeading()) ? "from AUTO"
                    : "as placed: the INTAKE must point AWAY from you (Options = it does now)");
        }
        telemetry.addData("Pinpoint", pinpoint == null ? "NOT CONFIGURED - camera-only TeleOp"
                : !pinpoint.ok() ? "calibrating: keep the robot STILL"
                : pinpointRecalibrations == 0 ? "ok" : "was drifting: recalibrated " + pinpointRecalibrations + " x");
        telemetry.addData("Flywheel", "%s   (Y)", flywheelOn ? "ON" : "off (RB spins it up)");
        telemetry.addData("Aim gate", "%s   (X)", aimGateOn ? "ON" : "OFF - balls go when the flywheel is ready");
        telemetry.addData("Drive", "%s   (LB)", BioBuzzMatchState.fieldCentric ? "FIELD-CENTRIC" : "robot-centric");
        telemetry.addData("Camera", vision == null ? "NOT FOUND: " + visionError : "ok");
        telemetry.addData("Diagnostics log", "%s   (Back/Share)", BioBuzzMatchState.diagnostics ? "ON" : "off");
        telemetry.addData("Battery", "%.2f V", robot.battery.getVoltage());
    }

    @Override
    public void start() {
        BioBuzzMatchState.rememberAlliance(alliance);
        settings.alliance = alliance;
        matchTimer.reset();
        lastTelemetryT = -1e9;
        cameraGate.setEnabled(aimGateOn);
        diag = new BioBuzzDiag("teleop_pp", BioBuzzMatchState.diagnostics);
        if (pinpoint != null) {
            pinpoint.update();
            pose.update(now(), pinpoint.xIn(), pinpoint.yIn(), pinpoint.headingDeg(), pinpoint.ok());
        }
        double h;
        switch (start) {
            case AUTO:
                // Options in INIT ("the intake points away from me now") wins over AUTO's heading, as a tap in the match
                h = headingSetInInit ? 0 : autoPose[2];
                pose.setPose(autoPose[0], autoPose[1], h);
                tagFix.poseFromStart();
                driveFlipDeg = headingSetInInit ? 0 : AUTO_HANDOFF_DRIVE_FLIP_DEG;
                break;
            case CELL_WALL:
                pose.setPose(AutoField.START_CELL_WALL.x, AutoField.START_CELL_WALL.y, AutoField.START_CELL_WALL.headingDeg);
                tagFix.poseFromStart();
                h = AutoField.START_CELL_WALL.headingDeg;
                break;
            case ALLIANCE_WALL:
                pose.setPose(AutoField.START_ALLIANCE_WALL.x, AutoField.START_ALLIANCE_WALL.y,
                        AutoField.START_ALLIANCE_WALL.headingDeg);
                tagFix.poseFromStart();
                h = AutoField.START_ALLIANCE_WALL.headingDeg;
                break;
            default:
                double fromAuto = BioBuzzMatchState.autoHeading();
                h = headingSetInInit || Double.isNaN(fromAuto) ? 0 : fromAuto;
                driveFlipDeg = headingSetInInit || Double.isNaN(fromAuto) ? 0 : AUTO_HANDOFF_DRIVE_FLIP_DEG;
                pose.setHeading(h);
        }
        fieldHeading = FieldHeading.standard(h);
        BioBuzzMatchState.clearAutoHeading();
        BioBuzzMatchState.clearAutoPose();
        diag.event("CONFIG", String.format("alliance=%s start=%s start_heading=%.1f pose_known=%s camera=%s pinpoint=%s"
                        + " pinpoint_recal=%d flywheel_on=%s aim_gate=%s field_centric=%s aim_trim=%.1f feed_power=%.2f"
                        + " feed_pause=%.2f spot=%s cam_back=%.1f cell_a=(%.1f,%.1f) cell_b=(%.1f,%.1f) battery=%.2f",
                alliance, start, h, pose.positionKnown() || pose.pending(), vision == null ? "MISSING " + visionError : "ok",
                pinpoint == null ? "MISSING" : pinpoint.status(), pinpointRecalibrations, flywheelOn, aimGateOn,
                BioBuzzMatchState.fieldCentric, settings.aimTrimDeg, settings.feedPower, settings.feedPauseSec,
                spot.has() ? String.format("%.1fin@%.0f/%s/%s", spot.rangeIn, spot.speed,
                        spot.cell, spot.source) : "none", PpConstants.CAMERA_BACK_IN, PpConstants.CELL_A_X,
                PpConstants.CELL_A_Y, PpConstants.CELL_B_X, PpConstants.CELL_B_Y, robot.battery.getVoltage()));
        robot.stowArm();
    }

    // ================================================================ LOOP

    @Override
    public void loop() {
        clearHubCache();
        double t = matchTimer.seconds();
        double now = now();
        boolean freshFrame = vision != null && vision.update();
        if (pinpoint != null) {
            pinpoint.update();
        }
        boolean pinOk = pinpoint != null && pinpoint.ok();
        double imuNow = Double.NaN;
        if (t - lastImuT >= 0.1 || !pinOk) {                    // backup heading only: 10 Hz (each read ~2-3 ms)
            imuNow = robot.headingDeg();
            lastImuT = t;
        }
        double driverHeading = fieldHeading.update(t, pinOk ? pinpoint.headingDeg() : Double.NaN, imuNow);

        // ---------------- Pose ----------------
        if (pinpoint != null) {
            pose.update(now, pinpoint.xIn(), pinpoint.yIn(), pinpoint.headingDeg(), pinOk);
            if (pose.rawOk()) {
                lastPinOkT = t;
            }
            if (pose.event() != null) {
                camAimT = -1e9;                                 // the camera offset was measured against the old pose
                boolean expired = pose.event().startsWith("START_EXPIRED");
                diag.event(expired ? "START_EXPIRED" : "POSE_JUMP", pose.event());
                setStatus(expired ? "Start position dropped (Pinpoint not ready): camera places the robot"
                        : "Pinpoint jumped: aiming by camera until a CELL is seen");
            }
            if (!pose.headingKnown() && pose.rawOk() && !Double.isNaN(driverHeading)) {
                pose.setHeading(driverHeading);                 // after a Pinpoint restart: the backup heading
            }
        }
        List<HiveVision.Target> seen = vision == null ? java.util.Collections.<HiveVision.Target>emptyList()
                : vision.targets(alliance);
        boolean pinRecent = t - lastPinOkT <= PINPOINT_GRACE_SEC;   // one bad I2C read doesn't drop the pose aim
        fixResults.clear();
        if (freshFrame) {
            for (HiveVision.Target s : seen) {
                fixResults.put(s.cell, applyFix(now, s));
            }
        }
        Mode mode = !pinRecent ? Mode.CAMERA_ONLY : pose.positionKnown() ? Mode.POSE
                : pose.headingKnown() ? Mode.HEADING_ONLY : Mode.CAMERA_ONLY;
        if (mode != lastMode) {
            diag.event("MODE", String.valueOf(mode));
            cameraGate.ballFed();                               // no give-way time left over from another mode
            poseGate.ballFed();
            if (lastMode != null) {
                gamepad1.rumbleBlips(mode == Mode.POSE ? 1 : 2);
            }
            lastMode = mode;
        }

        // ---------------- Target: our UP CELL ----------------
        CellMap.Place place = cells.target();
        HiveVision.Target cam = null;                           // the camera's view of it, if any
        for (HiveVision.Target s : seen) {                      // one UP / DOWN decision: CellMap's
            if (cells.place(s.cell.name()) == place && Boolean.TRUE.equals(cells.up(place))
                    && (cam == null || s.tagCount > cam.tagCount)) {
                cam = s;
            }
        }
        boolean downInView = false;                             // fallback: only CELLs marked DOWN in view
        if (cam == null && mode != Mode.POSE && !seen.isEmpty()) {
            // no pose: BioBuzz TeleOp's choice (most tags, then the CELL the speed follows), never a CELL marked DOWN
            for (HiveVision.Target s : seen) {
                if (!cells.notDown(s.cell.name())) {
                    downInView = true;
                } else if (cam == null || s.tagCount > cam.tagCount
                        || (s.tagCount == cam.tagCount && s.cell == shotSpeed.cell())) {
                    cam = s;
                }
            }
            downInView = downInView && cam == null;
        }
        HiveVision.Cell targetCell = cam != null ? cam.cell : cellNamed(cells.nameAt(place, alliance == HiveVision.Alliance.RED));
        TagFix.Result camFix = cam == null ? null : fixResults.get(cam.cell);
        if (cam != null && freshFrame && mode == Mode.POSE && TagFix.usableForAim(camFix)) {   // not rejected frames
            double[] at = pose.fieldAt(frameTime(cam, now));
            if (at != null) {                                   // where this frame puts the robot, vs the pose then
                double[] fv = TagFix.floorVector(cam.xIn, cam.yIn, cam.zIn, CAMERA_TILT_DEG);
                double[] m = TagFix.robotXY(at[2], fv[0], fv[1], cells.x(place), cells.y(place),
                        PpConstants.CAMERA_BACK_IN, PpConstants.CAMERA_LEFT_IN);
                camOffX = m[0] - at[0];
                camOffY = m[1] - at[1];
                camAimT = t;
            }
        }
        // Aim from the pose; for a moment after a frame, from the camera's position carried along by the odometry
        // (the offset follows every move made since the frame, so a sideways step still changes the aim)
        boolean camAimFresh = t - camAimT <= TARGET_MAX_AGE_SEC;
        ShotSolver.Aim aim = null;
        if (mode == Mode.POSE) {
            double cellUp = (cam != null ? cam.heightIn() : PpConstants.CELL_OPENING_HEIGHT_IN) - CAMERA_LENS_HEIGHT_IN;
            aim = ShotSolver.solve(pose.x() + (camAimFresh ? camOffX : 0), pose.y() + (camAimFresh ? camOffY : 0),
                    pose.headingDeg(), cells.x(place), cells.y(place), PpConstants.CAMERA_BACK_IN,
                    PpConstants.CAMERA_LEFT_IN, settings.aimTrimDeg, CAMERA_TILT_DEG, cellUp);
        }
        double camDist = cam == null ? Double.NaN : cam.horizontalIn();
        // Trusted pose (POSE mode: Pinpoint read recently, position + heading known, no jump since): the pose distance;
        // the camera only corrects the pose (TagFix) and is the fallback. A fresh UP camera range far off the pose range
        // (an untracked push TagFix still rejects) wins until the pose agrees again.
        double poseDist = aim != null ? aim.distanceIn : Double.NaN;
        boolean camFresh = cam != null && now - frameTime(cam, now) <= PpConstants.RANGE_FRESH_SEC;
        boolean camFreshUp = camFresh && cells.confirmedUp(cam.cell.name());
        // Compared with the Pinpoint pose at the frame's time, WITHOUT the camera aim offset (it comes from that same
        // frame: it would agree with itself); skipped while moving / turning fast
        double poseAtFrame = Double.NaN;
        if (aim != null && cam != null) {
            double[] at = pose.fieldAt(frameTime(cam, now));
            if (at != null) {
                double[] lens = ShotSolver.camera(at[0], at[1], at[2], PpConstants.CAMERA_BACK_IN,
                        PpConstants.CAMERA_LEFT_IN);
                poseAtFrame = Math.hypot(cells.x(place) - lens[0], cells.y(place) - lens[1]);
            }
        }
        boolean fast = pinRecent && (pose.speedIps() > PpConstants.FIX_MAX_SPEED_IPS
                || Math.abs(pose.turnRateDps()) > PpConstants.FIX_MAX_TURN_DPS);
        boolean camUsable = camFreshUp && !fast;
        boolean cameraWins = rangeDisagree.update(t, mode == Mode.POSE, poseAtFrame, camDist, camUsable, freshFrame);
        if (rangeDisagree.expired()) {
            diag.event("DIST_SOURCE", String.format("range dispute expired: pose used (pose %.1f, last camera %.1f)",
                    poseDist, rangeDisagree.rangeIn()));
        }
        // camera mode: the latest camera range, kept through a missed frame (RANGE_KEEP_SEC, then disputed)
        double camRange = cameraWins ? rangeDisagree.rangeIn() : camDist;
        boolean rangeDisputed = cameraWins && rangeDisagree.disputed(t);
        ShotSolver.DistanceSource distFrom = ShotSolver.distanceSource(PpConstants.DISTANCE_FROM_POSE,
                mode == Mode.POSE, poseDist, camRange, cameraWins);
        boolean disagree = distFrom == ShotSolver.DistanceSource.CAMERA_DISAGREE;
        if (disagree != lastDisagree) {
            diag.event("DIST_SOURCE", String.format("%s (pose %.1f camera %.1f)", disagree
                    ? "pose/camera disagree: camera used" : "pose used again", poseDist, camRange));
            lastDisagree = disagree;
        }
        if (rangeDisputed != lastDisputed) {
            diag.event("DIST_SOURCE", rangeDisputed ? "range disputed: holding (no camera range)" : "range resolved");
            lastDisputed = rangeDisputed;
        }
        double distance = ShotSolver.distance(distFrom, poseDist, camRange);
        // camera distance not from a fresh frame this loop (kept / expired): the SHOT SPOT drive mustn't move on it
        boolean rangeStale = ShotSpot.rangeStale(distFrom,
                distFrom == ShotSolver.DistanceSource.CAMERA_DISAGREE ? camUsable : camFresh);
        String distSource = distFrom.label;
        double aimError = aim == null ? Double.NaN : aim.errorDeg;
        // No pose aim (CAMERA_ONLY, or HEADING_ONLY before the first fix / after a jump): BioBuzz TeleOp's camera aim
        // and gate. With no CELL in view either, the gate leaves it to the driver, exactly as there.
        boolean useCameraAim = aim == null;
        boolean upAcquired = useCameraAim ? cam != null && cells.confirmedUp(cam.cell.name())
                : Boolean.TRUE.equals(cells.up(place));
        boolean downNow = useCameraAim ? downInView : Boolean.FALSE.equals(cells.up(place));
        boolean downHold = downVeto.update(downNow, upAcquired);
        double turnRate = pinRecent ? pose.turnRateDps() : 0;

        // ---------------- Buttons: speed presets, trim, labels ----------------
        if (gamepad1.yWasPressed()) {
            flywheelOn = !flywheelOn;
            diag.event("FLYWHEEL", flywheelOn ? "ON" : "OFF");
        }
        if (gamepad1.bWasPressed() && flywheelOn) {           // 13 Dec (team): B = flywheel OFF (LB is the unjam now)
            flywheelOn = false;
            diag.event("FLYWHEEL", "OFF (B)");
        }
        if (PP_LB_LABELS && gamepad1.left_bumper) {           // LB is the unjam: no LB + D-pad labels
            ShotResults.Result r = gamepad1.dpadUpWasPressed() ? ShotResults.Result.IN
                    : gamepad1.dpadDownWasPressed() ? ShotResults.Result.SHORT
                    : gamepad1.dpadRightWasPressed() ? ShotResults.Result.LONG
                    : gamepad1.dpadLeftWasPressed() ? ShotResults.Result.SIDE : null;
            if (r != null) {
                labelShot(r);
            }
        } else if (gamepad1.dpadUpWasPressed()) {
            setPreset(LAUNCHER_FAR_VELOCITY, "FAR");
        } else if (gamepad1.dpadDownWasPressed()) {
            setPreset(LAUNCHER_NEAR_VELOCITY, "NEAR");
        } else if (gamepad1.dpadRightWasPressed()) {
            launcherTrim += LAUNCHER_TRIM_STEP;
            diag.event("TRIM", String.format("%+.0f", launcherTrim));
        } else if (gamepad1.dpadLeftWasPressed()) {
            launcherTrim -= LAUNCHER_TRIM_STEP;
            diag.event("TRIM", String.format("%+.0f", launcherTrim));
        }
        boolean aimX = gamepad1.x;
        if (aimX && !lastAimX && shotSpeed.manual()) {          // X = the camera / pose speed again
            shotSpeed.setManual(false);
            launcherTrim = 0;
            diag.event("PRESET", "AUTO");
        }
        lastAimX = aimX;

        // ---------------- Volley + shot speed ----------------
        // FIRE: RB held (PP_FIRE_ON_HOLD, as BioBuzz TeleOp) or tapped. Held: let go = the volley (and the windmill)
        // stops in this very loop, not one loop later at volley.update
        boolean fireHeld = gamepad1.right_bumper;
        boolean firePressed = volley.holdToFire() ? fireHeld : gamepad1.rightBumperWasPressed();
        boolean volleyOn = volley.active() && !(volley.holdToFire() && !fireHeld);
        // 12 Dec night (team): RB only fires; X aims (turn, spot drive, robot-centric frame). PP_RB_AIMS = true: RB aims too.
        boolean aiming = (PP_RB_AIMS && volleyOn) || aimX;
        boolean shooting = volleyOn || aimX;                    // flywheel spin and the shot speed
        // Held while a pocket turns (from the speed commanded when it started); between pockets a new speed goes
        // through and the next pocket waits for the flywheel to be ready and settled at it
        boolean holdSpeed = SpeedLatch.hold(volleyOn, feeder.feeding(), Double.isNaN(distance));
        double autoSpeed = shotSpeed.update(t, Double.isNaN(distance) ? null : targetCell, distance, holdSpeed,
                launcherPreset);
        boolean spotSpeed = ShotSpot.useSavedSpeed(shooting, spot.isFor(targetCell), shotSpeed.manual(),
                poseGate.spotGaveWay(), distance, spot.rangeIn, PpConstants.SPOT_SPEED_WINDOW_IN);
        if (spotSpeed != lastSpotSpeed) {
            diag.event("SPOT_SPEED", spotSpeed ? String.format("saved %.0f (table %.0f) at %.1f in", spot.speed,
                    autoSpeed, distance) : "table speed again");
            lastSpotSpeed = spotSpeed;
        }
        spotWarning = shooting && spot.isFor(targetCell)
                ? ShotSpot.sourceWarning(spot.source, distFrom.kind()) : null;
        double baseSpeed = spotSpeed ? spot.speed : autoSpeed;
        // The speed follows one CELL and switches only after AUTO_SPEED_SWITCH_SEC: while it still follows another
        // CELL than the aim, no ball goes, and a speed latched for the old CELL is released (it qualifies again).
        boolean speedAuto = shotSpeed.source() == ShotSpeed.Source.AUTO || shotSpeed.source() == ShotSpeed.Source.AUTO_KEPT;
        CellMap.Place speedPlace = shotSpeed.cell() instanceof HiveVision.Cell
                ? cells.place(((HiveVision.Cell) shotSpeed.cell()).name()) : null;
        CellMap.Place aimPlace = targetCell == null ? null : cells.place(targetCell.name());
        boolean speedMismatch = speedAuto && speedPlace != null && aimPlace != null && speedPlace != aimPlace;
        if (speedMismatch && burstStarted) {
            burstStarted = false;
            shotSpeed.setManual(false);                         // only releases the latch (speedAuto: not manual)
            diag.event("SPEED_RELATCH", "aim moved to " + aimPlace + ", speed still on " + speedPlace);
        }
        // the FINAL target (trim included) is held while a pocket turns
        double launcherTarget = speedLatch.update(holdSpeed,
                Range.clip(baseSpeed + launcherTrim, 0, LAUNCHER_MAX_VELOCITY));
        // 12 Dec night (team): Y = flywheel on/off; RB firing (or a pocket still turning) spins it too; X alone doesn't
        // 13 Dec (team): PP_RB_WINDMILL_ONLY - RB is only the windmill, the flywheel is Y / B only
        boolean spin = PP_RB_WINDMILL_ONLY ? flywheelOn : SpeedLatch.spin(volleyOn, feeder.feeding(), flywheelOn);
        robot.setLauncherVelocity(spin ? launcherTarget : 0);
        boolean ready = robot.updateLauncherReady();
        double flywheel = robot.launcherVelocity();
        boolean settled = settle.update(t, launcherTarget, flywheel);
        if (!robot.isLauncherOn()) {
            readyRumbled = false;
        } else if (ready && !readyRumbled) {
            readyRumbled = true;
            gamepad1.rumble(200);
            diag.event("LAUNCHER_READY", String.format("%.0f t/s", flywheel));
        }

        // ---------------- Flower arm ----------------
        boolean sticksReleased = Math.abs(gamepad1.left_stick_x) < ARM_DEPLOY_MAX_STICK
                && Math.abs(gamepad1.left_stick_y) < ARM_DEPLOY_MAX_STICK
                && Math.abs(gamepad1.right_stick_x) < ARM_DEPLOY_MAX_STICK;
        if (gamepad1.aWasPressed()) {
            if (!BioBuzzRobot.armCalibrated()) {
                setStatus("Flower arm not calibrated - run BioBuzz Calibration");
            } else if (robot.armState() == BioBuzzRobot.ArmState.DEPLOYED) {
                robot.stowArm();
                diag.event("ARM", "STOW");
            } else if (sticksReleased) {
                robot.deployArm();
                diag.event("ARM", "DEPLOY");
            } else {
                setStatus("Stop the robot before deploying the arm");
                gamepad1.rumbleBlips(2);
            }
        }
        boolean armDeployed = robot.armState() == BioBuzzRobot.ArmState.DEPLOYED;

        // ---------------- Drive + aim ----------------
        double scale = 1.0;                                     // LB is the unjam now (no slow drive)
        if (armDeployed) {
            scale = Math.min(scale, ARM_DEPLOYED_DRIVE_SCALE);
        }
        double forward = -gamepad1.left_stick_y * scale;
        double strafe = gamepad1.left_stick_x * scale;
        double turn = gamepad1.right_stick_x * scale;
        TapHold.Event options = optionsButton.update(t, gamepad1.optionsWasPressed(), gamepad1.options);
        if (options == TapHold.Event.HOLD) {
            BioBuzzMatchState.fieldCentric = !BioBuzzMatchState.fieldCentric;
            gamepad1.rumbleBlips(BioBuzzMatchState.fieldCentric ? 1 : 2);
            diag.event("DRIVE_MODE", BioBuzzMatchState.fieldCentric ? "field-centric" : "robot-centric");
        } else if (options == TapHold.Event.TAP) {
            fieldHeading.reset();
            driverHeading = 0;
            pose.setHeading(0);
            driveFlipDeg = 0;
            gamepad1.rumble(200);
            setStatus("Heading set: the intake points AWAY from you now");
            diag.event("HEADING_SET", "driver: intake away (Options)");
        }
        // 13 Dec (team): camera-free position reset in our alliance-wall corners. Launcher against OUR wall, one side
        // against the side wall, intake toward the field (heading 0). R3 held = GARDEN corner (audience wall, the drivers'
        // right), L3 held = rear corner (the drivers' left). Held CORNER_RESET_HOLD_SEC (an accidental click does nothing); both at once = nothing.
        boolean l3 = gamepad1.left_stick_button, r3 = gamepad1.right_stick_button;
        if (l3 == r3) {
            cornerHoldT = Double.NaN;
            cornerDone = false;
        } else {
            if (Double.isNaN(cornerHoldT)) {
                cornerHoldT = t;
            }
            if (!cornerDone && t - cornerHoldT >= PpConstants.CORNER_RESET_HOLD_SEC) {
                cornerDone = true;
                double cx = -AutoField.WALL_IN + AutoField.HALF_LENGTH_IN;
                double cy = (r3 ? -1 : 1) * (AutoField.WALL_IN - AutoField.HALF_WIDTH_IN);
                pose.setPose(cx, cy, 0);
                tagFix.poseFromStart();
                fieldHeading.reset();
                driverHeading = 0;
                driveFlipDeg = 0;
                camAimT = -1e9;                                 // any camera offset was against the old pose
                gamepad1.rumbleBlips(3);
                String name = r3 ? "GARDEN corner" : "rear corner";
                setStatus("Position reset: " + name);
                diag.event("CORNER_RESET", String.format("%s -> (%.1f, %.1f, 0)", name, cx, cy));
            }
        }
        double driveHeading = pose.headingKnown() && pose.rawOk() ? pose.headingDeg() : driverHeading;
        if (BioBuzzMatchState.fieldCentric && !Double.isNaN(driveHeading) && !aiming) {
            double[] r = MecanumMath.driverToRobot(forward, strafe, driveHeading + driveFlipDeg);
            forward = r[0];
            strafe = r[1];
        }
        boolean driverTurns = Math.abs(gamepad1.right_stick_x) > PpConstants.STICK_OVERRIDE;
        boolean spotHold = false;
        if (aiming && !driverTurns) {
            if (useCameraAim) {
                if (cam != null) {
                    turn = HiveVision.aimTurnCw(cam.bearingDeg);
                }
            } else {
                turn = lock.turnCw(aimError, turnRate);
            }
        }
        if (!aiming || Math.abs(gamepad1.left_stick_y) >= 0.1) {
            rangeDisagree.driverTookOver();                     // drove by hand / let go of the aim
        }
        // a stale camera range, or the pose not verified since an expired dispute: the spot drive doesn't move
        boolean noRange = rangeStale || rangeDisagree.spotUnverified();
        if (aiming && spot.isFor(targetCell) && !burstStarted && !poseGate.spotGaveWay()
                && !armDeployed && !Double.isNaN(distance) && Math.abs(gamepad1.left_stick_y) < 0.1
                && (useCameraAim ? cam != null : Math.abs(aimError) < 10)) {
            double toSpot = MotionController.spotForward(distance, spot.rangeIn);
            forward = noRange ? 0 : toSpot;                     // never on a frozen / unverified reading
            spotHold = toSpot != 0;                             // still held: the gate's spot give-way timer runs
            spotStopped = noRange && toSpot != 0;
        } else {
            spotStopped = false;
        }
        robot.lastDriveHeadingDeg = driveHeading;
        robot.lastFieldDrive = BioBuzzMatchState.fieldCentric && !aiming;
        robot.driveTeleOp(forward, strafe, turn, 1.0);

        // ---------------- Spot save ----------------
        if (gamepad1.backWasPressed()) {
            if (cam == null || !cells.confirmedUp(cam.cell.name()) || Double.isNaN(distance)) {
                setStatus("Can't save the spot: our UP CELL isn't in view (or not seen UP yet)");
                gamepad1.rumbleBlips(2);
            } else {
                // the shot distance's source (the spot hold compares the two): pose when trusted, else the camera
                double spotDist = distance;
                settings.alliance = alliance;
                settings.ppSpotRangeIn = spotDist;              // PP's own keys: BioBuzz TeleOp's spot is never written
                settings.ppSpotSpeed = launcherTarget;
                settings.ppSpotCell = cam.cell;
                settings.ppSpotSource = distFrom.kind();
                spot = settings.ppSpot();
                launcherTrim = 0;                               // the saved speed includes it (used at the spot)
                boolean saved = settings.trySave();
                setStatus(saved ? String.format("SHOT SPOT saved: %.0f in (%s) to %s @ %.0f t/s", spotDist,
                        distSource, cam.cell, launcherTarget) : "SHOT SPOT save FAILED");
                diag.event("SPOT_SAVED", String.format("floor %.1f source %s camera %.1f pose %.1f cell %s speed %.0f"
                        + " saved=%s", spotDist, distSource, camDist, poseDist, cam.cell, launcherTarget, saved));
                gamepad1.rumble(500);
            }
        }

        // ---------------- Fire gate + windmill ----------------
        boolean aimOk;
        String holdWhy = null;
        boolean rangeHold = rangeDisputed && !shotSpeed.manual();   // not on the disputed pose range (D-pad preset: go)
        if (downHold) {                                         // G417: never at a CELL marked DOWN (any mode)
            aimOk = false;
            holdWhy = "DOWN CELL seen: holding";
        } else if (!aimGateOn) {
            aimOk = true;
        } else if (useCameraAim) {
            aimOk = cameraGate.update(t, volleyOn, ready, cam != null, cam != null ? cam.bearingDeg : 0, turn, spotHold);
            if (!aimOk) {
                holdWhy = "camera " + cameraGate.state();
            }
        } else {
            boolean spotBefore = poseGate.spotGaveWay();
            aimOk = poseGate.update(t, volleyOn, ready, aimError, turnRate, cam != null ? cam.bearingDeg : Double.NaN,
                    spotHold, driverTurns);
            switch (poseGate.hold()) {
                case SPOT:
                    holdWhy = "driving to the SHOT SPOT";
                    break;
                case DRIVER_TURNING:
                    holdWhy = "driver turning";
                    break;
                case TURNING:
                    holdWhy = "turning";
                    break;
                case AIM:
                    holdWhy = String.format("aim %.1f deg off", aimError);
                    break;
                case CAMERA:
                    holdWhy = String.format("camera says %.1f deg off (pose %.1f)", cam.bearingDeg, aimError);
                    break;
                default:
                    break;
            }
            if (poseGate.spotGaveWay() && !spotBefore) {
                diag.event("SPOT_GIVEWAY", String.format("%.1f in from the spot", distance - spot.rangeIn));
            }
            if (poseGate.gaveWay() && !lastGaveWay) {           // once per ball, not every loop until it moves
                diag.event("AIM_GIVEWAY", holdWhy + " hold=" + poseGate.hold());
            }
            lastGaveWay = poseGate.gaveWay();
        }
        if (rangeHold && !downHold) {                           // after the gates: their give-way timers keep running
            aimOk = false;
            holdWhy = "range disputed: holding";
        }
        int indexerTicks = robot.indexerTicks();
        if (speedMismatch && holdWhy == null) {
            holdWhy = "shot speed switching to the new CELL";
        }
        double intakePower = gamepad1.right_trigger - gamepad1.left_trigger;
        boolean pocketEnded = false;
        if (gamepad1.left_bumper) {                           // 13 Dec (team): LB = unjam (was B)
            feeder.reset();
            robot.setIndexerPower(-INDEXER_UNJAM_POWER);
        } else {
            // continuous fire: ready + settled only before the first ball; the aim gates pause it
            robot.setIndexerPower(PP_RB_WINDMILL_ONLY                // RB = the windmill, paced as before: each pocket
                    ? feeder.update(t, indexerTicks, ready, settled && !speedMismatch, volleyOn)   // waits for the flywheel (no aim wait)
                    : CONTINUOUS_FIRE
                    ? feeder.update(t, indexerTicks, ready && settled, aimOk && !speedMismatch, volleyOn)
                    : feeder.update(t, indexerTicks, ready, aimOk && settled && !speedMismatch, volleyOn));
            String feedEvent = feeder.event();
            pocketEnded = feedEvent != null && feedEvent.startsWith("SHOT");
            if (feedEvent != null) {
                diag.event("FEED", feedEvent + String.format(" | launcher %.0f t/s target %.0f settled %s", flywheel,
                        launcherTarget, settled));
                if (feedEvent.startsWith("SHOT")) {
                    poseGate.ballFed();
                    cameraGate.ballFed();                       // each ball earns its own give-way time
                    burstStarted = volleyOn;
                }
                if (feedEvent.startsWith("JAM")) {
                    setStatus("Windmill " + feedEvent + " - hold LB to unjam");
                    gamepad1.rumbleBlips(1);
                }
            }
        }
        boolean feeding = feeder.feeding();
        if (volleyOn && aimOk) {
            intakePower = Math.max(intakePower, 0) + FEED_INTAKE_BOOST;
        }
        robot.setIntake(intakePower);
        if (gamepad1.left_bumper != lastUnjam) {
            diag.event(gamepad1.left_bumper ? "UNJAM_PRESS" : "UNJAM_RELEASE", "indexer ticks " + indexerTicks);
            lastUnjam = gamepad1.left_bumper;
        }

        // ---------------- Launched balls ----------------
        velT[velN % velT.length] = t;
        velV[velN % velV.length] = flywheel;
        velN++;
        if (feeding) {
            lastFeedingT = t;
        }
        boolean watchGrab = robot.isLauncherOn() && (feeding || grabs.active() || t - lastFeedingT <= GRAB_WATCH_SEC);
        double amps = watchGrab ? robot.launcherCurrentAmps() : Double.NaN;
        double flywheelTarget = robot.isLauncherOn() ? robot.launcherTarget() : 0;
        grabs.sample(t, flywheel, flywheelTarget, indexerTicks, feeder.targetTicks(), feeding, amps);
        // a passed pocket ends the counter's pocket (continuous fire turns through many: up to 2 balls each)
        boolean ball = ballCounter.update(t, feeding && !pocketEnded, flywheelTarget, flywheel);
        if (ball) {
            logBall(t, distance, distSource, launcherTarget, baseSpeed, aimError, turnRate, mode, cam);
        }
        for (GrabTracker.Grab g = grabs.poll(); g != null; g = grabs.poll()) {
            diag.event("GRAB", String.format("ball=%d pre=%.0f target=%.0f launch_err=%+.0f depth=%.0f recovery_s=%.3f"
                            + " drops=%d overlapped=%s", g.ball, g.preTps, g.targetTps, g.launchErrorTps(), g.depthTps(),
                    g.recoverySec, g.drops, g.overlapped));
        }

        // ---------------- Volley state ----------------
        volley.update(t, firePressed, gamepad1.left_bumper, feeder.shots(), ball, feeder.jammed());
        if (volley.event() != null) {
            diag.event(volley.active() ? "VOLLEY_START" : "VOLLEY_STOP", volley.event()
                    + String.format(" mode=%s dist=%.1f(%s) aim_err=%.1f", mode, distance, distSource, aimError));
        }
        if (volley.active() != lastVolley) {
            if (volley.active()) {
                gamepad1.rumble(150);
            } else {
                burstStarted = false;
                poseGate.reset();
                cameraGate.ballFed();
                if (volley.lastStop() == VolleyFire.Stop.EMPTY) {
                    gamepad1.rumbleBlips(2);
                }
            }
            lastVolley = volley.active();
        }

        // ---------------- Logs, reminders, telemetry ----------------
        if (t - lastPoseLogT >= PpConstants.POSE_LOG_PERIOD_SEC) {
            lastPoseLogT = t;
            diag.event("POSE", String.format("mode=%s x=%.1f y=%.1f hdg=%.1f target=%s dist=%.1f(%s) aim_err=%.1f"
                            + " fixes=%d outliers=%d snaps=%d last_residual=%.1f", mode,
                    pose.positionKnown() ? pose.x() : Double.NaN, pose.positionKnown() ? pose.y() : Double.NaN,
                    pose.headingKnown() ? pose.headingDeg() : Double.NaN, place, distance, distSource, aimError, fixes,
                    outliers, snaps, lastResidual));
        }
        if (!endgameWarned && t >= 100) {
            endgameWarned = true;
            gamepad1.rumbleBlips(3);
            setStatus("20 s left - PARK in the LOADING ZONE");
            diag.event("ENDGAME_WARNING", "20 s left");
        }
        diag.sample(robot, gamepad1, cam, feeding ? "FEEDING" : (gamepad1.left_bumper ? "UNJAM" : volley.active() ? "VOLLEY" : ""));
        if (t - lastTelemetryT >= PpConstants.TELEMETRY_PERIOD_SEC) {
            lastTelemetryT = t;
            showTelemetry(mode, place, distance, distSource, baseSpeed, launcherTarget, flywheel, ready, settled, aimError,
                    holdWhy, cam);
        }
    }

    @Override
    public void stop() {
        robot.stopAll();
        if (vision != null) {
            vision.close();
        }
        diag.close();
    }

    // ================================================================ helpers

    private TagFix.Result applyFix(double now, HiveVision.Target s) {
        double[] fv = TagFix.floorVector(s.xIn, s.yIn, s.zIn, CAMERA_TILT_DEG);
        String before = cells.target().toString();
        TagFix.Result r = tagFix.apply(now, pose, cells, s.cell.name(), s.tagCount, fv[0], fv[1], s.heightIn(),
                frameTime(s, now));
        if (!before.equals(cells.target().toString())) {
            diag.event("TARGET", "UP CELL now at " + cells.target() + " (" + s.cell + ")");
        }
        switch (r) {
            case CORRECTED:
                fixes++;
                lastResidual = tagFix.residualIn();
                break;
            case OUTLIER:
                outliers++;
                lastResidual = tagFix.residualIn();
                break;
            case FIRST_FIX:
            case SNAPPED:
                snaps++;
                camAimT = -1e9;                                 // the pose moved: an earlier camera offset is stale
                gamepad1.rumble(100);
                break;
            default:
                break;
        }
        if (tagFix.event() != null) {
            diag.event("POSE_FIX", tagFix.event());
        }
        return r;
    }

    private static double frameTime(HiveVision.Target s, double now) {
        return s.frameNanos > 0 ? s.frameNanos * 1e-9 : now - PpConstants.FIX_DEFAULT_LATENCY_SEC;
    }

    private static double now() {
        return System.nanoTime() * 1e-9;                         // the camera's frame times use this clock
    }

    private void clearHubCache() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }

    private static HiveVision.Cell cellNamed(String name) {
        try {
            return name == null ? null : HiveVision.Cell.valueOf(name);
        } catch (IllegalArgumentException e) {
            return null;
        }
    }

    private void setPreset(double speed, String name) {
        launcherPreset = speed;
        presetName = name;
        launcherTrim = 0;
        shotSpeed.setManual(true);
        diag.event("PRESET", name + " " + speed + " (manual)");
    }

    private void logBall(double t, double distance, String distSource, double target, double base, double aimError,
                         double turnRate, Mode mode, HiveVision.Target cam) {
        double table = Double.isNaN(distance) ? Double.NaN : shotSpeed.tableSpeed(distance);
        double launchVel = Double.NEGATIVE_INFINITY, lowVel = Double.POSITIVE_INFINITY;
        for (int i = 0; i < Math.min(velN, velT.length); i++) {
            if (t - velT[i] <= 0.35) {
                launchVel = Math.max(launchVel, velV[i]);
                lowVel = Math.min(lowVel, velV[i]);
            }
        }
        ShotResults.Ball b = shotResults.launched(t, distance, target, launcherTrim, table);
        grabs.ballCounted(t, b.number);
        diag.event("BALL", String.format("ball=%d volley_ball=%d mode=%s floor_in=%.1f dist_source=%s cell=%s tags=%d"
                        + " bearing=%.1f source=%s base=%.0f trim=%+.0f target=%.0f table=%.0f vel=%.0f dip=%.0f aim_err=%.2f"
                        + " turn_dps=%.1f pose_x=%.1f pose_y=%.1f pose_hdg=%.1f battery=%.2f", b.number, volley.balls() + 1,
                mode, distance, distSource, cam == null ? "none" : cam.cell, cam == null ? 0 : cam.tagCount,
                cam == null ? Double.NaN : cam.bearingDeg, shotSpeed.source(), base, launcherTrim, target, table,
                launchVel, launchVel - lowVel, aimError, turnRate, pose.positionKnown() ? pose.x() : Double.NaN,
                pose.positionKnown() ? pose.y() : Double.NaN, pose.headingKnown() ? pose.headingDeg() : Double.NaN,
                robot.battery.getVoltage()));
    }

    private void labelShot(ShotResults.Result r) {
        double t = matchTimer.seconds();
        ShotResults.Ball b = shotResults.label(t, r);
        if (b == null) {
            setStatus(r + " not saved: no recent ball waits for a result");
            gamepad1.rumbleBlips(2);
            return;
        }
        gamepad1.rumble(150);
        setStatus(String.format("Ball %d: %s  (%.0f in, %.0f t/s)", b.number, r, b.floorIn, b.targetTps));
        diag.event("SHOT_RESULT", String.format("ball=%d result=%s floor_in=%.1f target=%.0f trim=%+.0f table=%.0f"
                        + " offset=%+.0f age_s=%.1f", b.number, r, b.floorIn, b.targetTps, b.trimTps, b.tableTps,
                b.targetTps - b.tableTps, t - b.t));
    }

    private void showTelemetry(Mode mode, CellMap.Place place, double distance, String distSource, double base,
                               double target, double flywheel, boolean ready, boolean settled, double aimError,
                               String holdWhy, HiveVision.Target cam) {
        telemetry.clear();
        String modeText = mode == Mode.POSE ? "PINPOINT + tags"
                : mode == Mode.HEADING_ONLY ? "camera aim (position not known yet - point the camera at our CELL)"
                : "CAMERA ONLY (no Pinpoint)";
        telemetry.addData("Aim", "%s   %s", modeText, volley.active() ? "** VOLLEY **"
                : volley.holdToFire() ? "hold RB = fire" : "RB = volley");
        if (pose.positionKnown()) {
            telemetry.addData("Robot", "x %.0f  y %.0f  hdg %.0f   fixes %d, last %.1f in off", pose.x(), pose.y(),
                    pose.headingDeg(), fixes + snaps, lastResidual);
        }
        telemetry.addData("Target", "CELL %s (%s)   %s", place, cells.up(place) == null ? "UP?"
                : cells.up(place) ? "UP" : "DOWN", Double.isNaN(distance) ? "no distance"
                : String.format("%.0f in (%s)", distance, distSource));
        if (!Double.isNaN(aimError)) {
            telemetry.addData("Aim error", "%.1f deg%s", aimError, cam != null ? "  (camera sees it)" : "");
        }
        String speedName = shotSpeed.source() == ShotSpeed.Source.MANUAL ? "MANUAL " + presetName
                : shotSpeed.source() == ShotSpeed.Source.PRESET ? presetName : "AUTO";
        telemetry.addData("Shot speed", "%s %.0f %+.0f = %.0f t/s   (D-pad: UP far, DOWN near, RIGHT/LEFT trim)",
                speedName, base, launcherTrim, target);
        telemetry.addData("Launcher", "%s  actual %.0f t/s%s   flywheel %s", !robot.isLauncherOn() ? "OFF"
                : ready ? (settled ? "READY" : "READY, settling") : "spinning up", flywheel,
                flywheelOn ? "" : " (Y: off)", flywheelOn ? "ON (Y)" : "off (Y)");
        if (holdWhy != null && volley.active()) {
            telemetry.addData("BALL HELD", "%s  (goes anyway after %.1f s)", holdWhy, PpConstants.FIRE_GIVEWAY_SEC);
        }
        if (spotStopped) {
            telemetry.addData("SHOT SPOT", "spot drive stopped: no range");
        }
        if (spotWarning != null) {
            telemetry.addData("SHOT SPOT", "%s, distance now from %s - save it again (Back)", spotWarning,
                    distSource);
        }
        telemetry.addData("Windmill", gamepad1.left_bumper ? "UNJAM" : String.format("%s  pockets %d%s  volley balls %d",
                feeder.stateName(), feeder.shots(), feeder.jams() > 0 ? "  jams " + feeder.jams() : "", volley.balls()));
        int waiting = shotResults.waiting(matchTimer.seconds());
        telemetry.addData("Balls", "%d out, results %d (IN %d)%s", shotResults.balls(), shotResults.labelled(),
                shotResults.count(ShotResults.Result.IN), waiting > 0 ? "  " + waiting + " waiting: LB + D-pad" : "");
        telemetry.addData("Drive", "%s%s", BioBuzzMatchState.fieldCentric ? "FIELD-CENTRIC" : "robot-centric",
                robot.armState() == BioBuzzRobot.ArmState.DEPLOYED ? ", ARM OUT - precision" : "");
        if (statusTimer.seconds() < 3 && !status.isEmpty()) {
            telemetry.addData("Note", status);
        }
        String warning = robot.launcherWarning();
        if (warning != null) {
            telemetry.addData("WARNING", warning);
        }
        telemetry.addData("Battery", "%.2f V", robot.battery.getVoltage());
        if (diag.enabled()) {
            telemetry.addData("Diag log", diag.status());
        }
    }

    private void setStatus(String s) {
        status = s;
        statusTimer.reset();
    }
}
