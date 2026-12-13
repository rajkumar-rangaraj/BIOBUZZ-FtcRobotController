package org.firstinspires.ftc.teamcode.biobuzz.pp;

import static org.firstinspires.ftc.teamcode.biobuzz.BioBuzzConstants.*;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.biobuzz.BallCounter;
import org.firstinspires.ftc.teamcode.biobuzz.BioBuzzDiag;
import org.firstinspires.ftc.teamcode.biobuzz.BioBuzzMatchState;
import org.firstinspires.ftc.teamcode.biobuzz.BioBuzzRobot;
import org.firstinspires.ftc.teamcode.biobuzz.HiveVision;
import org.firstinspires.ftc.teamcode.biobuzz.Pinpoint;
import org.firstinspires.ftc.teamcode.biobuzz.PinpointInitCheck;
import org.firstinspires.ftc.teamcode.biobuzz.ShotFeeder;
import org.firstinspires.ftc.teamcode.biobuzz.ShotResults;
import org.firstinspires.ftc.teamcode.biobuzz.ShotSpeed;
import org.firstinspires.ftc.teamcode.biobuzz.TeleOpSettings;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/*
 * BIOBUZZ SHOT TABLE - collect distance -> flywheel speed data (SHOT_TABLE_GUIDE.md). ONE gamepad.
 * The distances are TeleOp PP's: the Pinpoint pose (FieldPose, corrected by the HIVE tags with TagFix) to our UP CELL
 * (CellMap), and the camera's floor distance when it sees that CELL. Rows go to /sdcard/BioBuzzLogs/shot_table.csv.
 *
 *   Left stick / right stick X   drive (robot-centric) / turn
 *   X            (hold)          aim at the CELL with the camera (turn only)
 *   Y                            flywheel on / off
 *   D-pad UP / DOWN              speed +/- 25 t/s;  RIGHT / LEFT: +/- 10 t/s
 *   RB           (hold)          fire (one ball per pocket, waits for the flywheel)
 *   B            (hold)          unjam
 *   Right / left trigger         intake IN / OUT
 *   LB + D-pad                   what the ball did: UP = LONG, DOWN = SHORT, LEFT = SIDE, RIGHT = IN
 *   LB + X                       clear this row's counts
 *   Back / Share                 SAVE this row (then the counts start again)
 *
 * INIT: B = RED, A = BLUE; D-pad LEFT / RIGHT = start (CELL wall by default); Options = the intake points away from
 * you now (CAMERA start). KEEP THE ROBOT STILL (the Pinpoint calibrates its gyro).
 */
@TeleOp(name = "BioBuzz Shot Table", group = "BioBuzz Test")
public class BioBuzzShotTable extends OpMode {

    enum Start { AUTO("AUTO's last pose"), CAMERA("CAMERA: first CELL sighting places the robot (intake AWAY from you)"),
        CELL_WALL("CELL wall start (as AUTO)"), ALLIANCE_WALL("ALLIANCE wall start (as AUTO)");

        final String label;

        Start(String label) {
            this.label = label;
        }
    }

    private static final double SPEED_STEP_BIG = 25, SPEED_STEP_SMALL = 10;
    private static final double PINPOINT_GRACE_SEC = 0.25;
    private static final int SAVED_ROWS_SHOWN = 8;

    private BioBuzzRobot robot;
    private List<LynxModule> hubs;
    private HiveVision vision;
    private String visionError = null;
    private HiveVision.Alliance alliance = BioBuzzMatchState.alliance;
    private TeleOpSettings settings = new TeleOpSettings();

    private Pinpoint pinpoint;
    private final PinpointInitCheck pinpointCheck = PinpointInitCheck.standard();
    private int pinpointRecalibrations = 0;
    private double[] autoPose;
    private Start start = Start.CELL_WALL;
    private boolean headingSetInInit = false;
    private final FieldPose pose = FieldPose.standard();
    private final CellMap cells = CellMap.standard();
    private final TagFix tagFix = TagFix.standard();

    private final ShotSpeed shotSpeed = ShotSpeed.standard();   // only its table (tableSpeed): the speed is manual
    private ShotFeeder feeder = ShotFeeder.standard();
    private final BallCounter ballCounter = BallCounter.forTuning();
    private final double[] velT = new double[24], velV = new double[24];
    private int velN = 0;
    private boolean flywheelOn = false;
    private double speed = LAUNCHER_NEAR_VELOCITY;
    private boolean readyRumbled = false;
    private boolean lastUnjam = false;
    private double firedTarget = Double.NaN;                 // the flywheel target of the last pocket fired

    private final ShotTableRow row = new ShotTableRow();
    private final List<String> savedRows = new ArrayList<>();
    private int ballsTotal = 0;

    private BioBuzzDiag diag = new BioBuzzDiag("shot_table", false);
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime statusTimer = new ElapsedTime();
    private String status = "";
    private double lastTelemetryT = -1e9, lastPinOkT = -1e9;

    // ================================================================ INIT

    @Override
    public void init() {
        robot = new BioBuzzRobot(hardwareMap);
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        settings = TeleOpSettings.load();
        feeder = ShotFeeder.fromSettings(settings).skipEmptyPockets(SHOT_SKIP_EMPTY_PAUSE, settings.feedEmptyWaitSec);
        autoPose = BioBuzzMatchState.autoPose();
        pinpoint = Pinpoint.tryCreate(hardwareMap);
        if (pinpoint != null && autoPose == null) {
            pinpoint.reset();                                   // robot still: the gyro calibrates now
        }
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
        if (startNext || startPrev) {
            Start[] all = Start.values();
            int step = startNext ? 1 : all.length - 1;
            do {
                start = all[(start.ordinal() + step) % all.length];
            } while (start == Start.AUTO && autoPose == null);
        }
        if (gamepad1.optionsWasPressed()) {
            headingSetInInit = true;
            BioBuzzMatchState.clearAutoHeading();
        }
        if (pinpoint != null) {
            pinpoint.update();
            if (start != Start.AUTO && pinpointCheck.update(pinpoint.ok(), pinpoint.headingDeg(), robot.headingDeg())) {
                pinpoint.reset();                               // drifting gyro (moved while calibrating)
                pinpointRecalibrations++;
            }
        }
        if (timer.seconds() - lastTelemetryT < PpConstants.TELEMETRY_PERIOD_SEC) {
            return;
        }
        lastTelemetryT = timer.seconds();
        telemetry.clear();
        telemetry.addData("SHOT TABLE", "collect distance -> flywheel speed (SHOT_TABLE_GUIDE.md)");
        telemetry.addData("Alliance", "%s   (B/Circle = RED, A/Cross = BLUE)  <-- CHECK", alliance);
        telemetry.addData("Start", "%s   (D-pad LEFT/RIGHT)", start.label);
        if (start == Start.CAMERA) {
            telemetry.addData("Heading", headingSetInInit ? "set in INIT: intake AWAY from you"
                    : "as placed: the INTAKE must point AWAY from you (Options = it does now)");
        }
        telemetry.addData("Pinpoint", pinpoint == null ? "NOT CONFIGURED - no pose distance"
                : !pinpoint.ok() ? "calibrating: keep the robot STILL"
                : pinpointRecalibrations == 0 ? "ok" : "was drifting: recalibrated " + pinpointRecalibrations + " x");
        telemetry.addData("Camera", vision == null ? "NOT FOUND: " + visionError : "ok");
        telemetry.addData("Battery", "%.2f V", robot.battery.getVoltage());
        telemetry.addData("Note", "KEEP THE ROBOT STILL until Pinpoint says ok");
    }

    @Override
    public void start() {
        BioBuzzMatchState.rememberAlliance(alliance);
        timer.reset();
        lastTelemetryT = -1e9;
        diag = new BioBuzzDiag("shot_table", true);
        if (pinpoint != null) {
            pinpoint.update();
            pose.update(now(), pinpoint.xIn(), pinpoint.yIn(), pinpoint.headingDeg(), pinpoint.ok());
        }
        double h;
        switch (start) {
            case AUTO:
                h = headingSetInInit ? 0 : autoPose[2];
                pose.setPose(autoPose[0], autoPose[1], h);
                tagFix.poseFromStart();
                break;
            case CELL_WALL:
                h = AutoField.START_CELL_WALL.headingDeg;
                pose.setPose(AutoField.START_CELL_WALL.x, AutoField.START_CELL_WALL.y, h);
                tagFix.poseFromStart();
                break;
            case ALLIANCE_WALL:
                h = AutoField.START_ALLIANCE_WALL.headingDeg;
                pose.setPose(AutoField.START_ALLIANCE_WALL.x, AutoField.START_ALLIANCE_WALL.y, h);
                tagFix.poseFromStart();
                break;
            default:
                double fromAuto = BioBuzzMatchState.autoHeading();
                h = headingSetInInit || Double.isNaN(fromAuto) ? 0 : fromAuto;
                pose.setHeading(h);
        }
        BioBuzzMatchState.clearAutoHeading();
        BioBuzzMatchState.clearAutoPose();
        diag.event("CONFIG", String.format(Locale.US, "alliance=%s start=%s start_heading=%.1f camera=%s pinpoint=%s"
                        + " pinpoint_recal=%d aim_trim=%.1f speed=%.0f battery=%.2f", alliance, start, h,
                vision == null ? "MISSING " + visionError : "ok", pinpoint == null ? "MISSING" : pinpoint.status(),
                pinpointRecalibrations, settings.aimTrimDeg, speed, robot.battery.getVoltage()));
        robot.stowArm();
    }

    // ================================================================ LOOP

    @Override
    public void loop() {
        clearHubCache();
        double t = timer.seconds();
        double now = now();
        boolean freshFrame = vision != null && vision.update();
        if (pinpoint != null) {
            pinpoint.update();
        }
        boolean pinOk = pinpoint != null && pinpoint.ok();

        // ---------------- Pose (as TeleOp PP) ----------------
        if (pinpoint != null) {
            pose.update(now, pinpoint.xIn(), pinpoint.yIn(), pinpoint.headingDeg(), pinOk);
            if (pose.rawOk()) {
                lastPinOkT = t;
            }
            if (pose.event() != null) {
                diag.event(pose.event().startsWith("START_EXPIRED") ? "START_EXPIRED" : "POSE_JUMP", pose.event());
                setStatus("Pose reset: show the camera our CELL");
            }
        }
        List<HiveVision.Target> seen = vision == null ? java.util.Collections.<HiveVision.Target>emptyList()
                : vision.targets(alliance);
        if (freshFrame) {
            for (HiveVision.Target s : seen) {
                applyFix(now, s);
            }
        }
        boolean poseMode = t - lastPinOkT <= PINPOINT_GRACE_SEC && pose.positionKnown();

        // ---------------- Target: our UP CELL (as TeleOp PP) ----------------
        CellMap.Place place = cells.target();
        HiveVision.Target cam = null;
        for (HiveVision.Target s : seen) {
            if (cells.place(s.cell.name()) == place && Boolean.TRUE.equals(cells.up(place))
                    && (cam == null || s.tagCount > cam.tagCount)) {
                cam = s;
            }
        }
        if (cam == null && !poseMode) {                         // no pose: any of our CELLs not marked DOWN
            for (HiveVision.Target s : seen) {
                if (cells.notDown(s.cell.name()) && (cam == null || s.tagCount > cam.tagCount)) {
                    cam = s;
                }
            }
        }
        String cellName = cam != null ? cam.cell.name() : cells.nameAt(place, alliance == HiveVision.Alliance.RED);
        double poseDist = Double.NaN;
        if (poseMode) {
            double cellUp = (cam != null ? cam.heightIn() : PpConstants.CELL_OPENING_HEIGHT_IN) - CAMERA_LENS_HEIGHT_IN;
            poseDist = ShotSolver.solve(pose.x(), pose.y(), pose.headingDeg(), cells.x(place), cells.y(place),
                    PpConstants.CAMERA_BACK_IN, PpConstants.CAMERA_LEFT_IN, settings.aimTrimDeg, CAMERA_TILT_DEG,
                    cellUp).distanceIn;
        }
        double camDist = cam == null ? Double.NaN : cam.horizontalIn();
        double tableNow = Double.isNaN(poseDist) ? Double.NaN : shotSpeed.tableSpeed(poseDist);

        // ---------------- Buttons: speed, labels, clear, save ----------------
        boolean up = gamepad1.dpadUpWasPressed(), down = gamepad1.dpadDownWasPressed();
        boolean left = gamepad1.dpadLeftWasPressed(), right = gamepad1.dpadRightWasPressed();
        boolean xPressed = gamepad1.xWasPressed();
        if (gamepad1.yWasPressed()) {
            flywheelOn = !flywheelOn;
            diag.event("FLYWHEEL", flywheelOn ? "ON" : "OFF");
        }
        // RB held or a pocket still turning: the speed is locked (the pocket's ball leaves at the speed it started with)
        boolean speedLocked = gamepad1.right_bumper || feeder.feeding();
        if (feeder.feeding()) {                                 // only a pocket that really turns sets the shot speed
            firedTarget = speed;
        }
        double ballTarget = Double.isNaN(firedTarget) ? speed : firedTarget;
        if (gamepad1.left_bumper) {
            ShotResults.Result r = ShotTableRow.labelFor(up, down, left, right);
            if (r != null) {
                row.label(r, ballTarget);
                gamepad1.rumble(150);
                setStatus("Counted " + r);
                diag.event("LABEL", String.format(Locale.US, "result=%s pose_in=%.1f camera_in=%.1f speed=%.0f"
                                + " row_in=%d short=%d long=%d side=%d", r, poseDist, camDist, ballTarget,
                        row.count(ShotResults.Result.IN), row.count(ShotResults.Result.SHORT),
                        row.count(ShotResults.Result.LONG), row.count(ShotResults.Result.SIDE)));
            }
            if (xPressed) {
                diag.event("CLEAR", "row counts cleared (" + row.total() + ")");
                row.clear();
                gamepad1.rumbleBlips(1);
                setStatus("Row cleared");
            }
        } else {
            double step = up ? SPEED_STEP_BIG : down ? -SPEED_STEP_BIG : right ? SPEED_STEP_SMALL
                    : left ? -SPEED_STEP_SMALL : 0;
            if (step != 0 && speedLocked) {
                setStatus("Speed locked while firing (let go of RB, wait for the windmill)");
            } else if (step != 0) {
                speed = ShotTableRow.adjustSpeed(speed, step);
                diag.event("SPEED", String.format(Locale.US, "%.0f", speed));
                if (row.total() > 0) {
                    setStatus(String.format(Locale.US, "Row was shot at %.0f: set it back, or save is refused"
                            + " (LB + X to clear)", row.rowTarget()));
                }
            }
        }
        if (gamepad1.backWasPressed()) {
            saveRow(poseDist, camDist, cam, cellName, tableNow);
        }

        // ---------------- Flywheel ----------------
        boolean fire = gamepad1.right_bumper;
        // RB let go mid-pocket: the flywheel stays up until the feeder has finished the pocket
        robot.setLauncherVelocity(flywheelOn || fire || feeder.feeding() ? speed : 0);
        boolean ready = robot.updateLauncherReady();
        double flywheel = robot.launcherVelocity();
        if (!robot.isLauncherOn()) {
            readyRumbled = false;
        } else if (ready && !readyRumbled) {
            readyRumbled = true;
            gamepad1.rumble(200);
        }

        // ---------------- Drive + aim (X: camera, turn only) ----------------
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;
        if (gamepad1.x && !gamepad1.left_bumper && cam != null) {
            turn = HiveVision.aimTurnCw(cam.bearingDeg);
        }
        robot.lastDriveHeadingDeg = Double.NaN;
        robot.lastFieldDrive = false;
        robot.drive(forward, strafe, turn, 1.0);

        // ---------------- Windmill + intake ----------------
        double intakePower = gamepad1.right_trigger - gamepad1.left_trigger;
        int indexerTicks = robot.indexerTicks();
        if (gamepad1.b) {
            feeder.reset();
            robot.setIndexerPower(-INDEXER_UNJAM_POWER);
        } else {
            robot.setIndexerPower(feeder.update(t, indexerTicks, ready, true, fire));
            String feedEvent = feeder.event();
            if (feedEvent != null) {
                diag.event("FEED", feedEvent + String.format(Locale.US, " | launcher %.0f t/s target %.0f", flywheel,
                        speed));
                if (feedEvent.startsWith("JAM")) {
                    setStatus("Windmill " + feedEvent + " - hold B to unjam");
                    gamepad1.rumbleBlips(1);
                }
            }
        }
        if (fire) {
            intakePower = Math.max(intakePower, 0) + FEED_INTAKE_BOOST;
        }
        robot.setIntake(intakePower);
        if (gamepad1.b != lastUnjam) {
            diag.event(gamepad1.b ? "UNJAM_PRESS" : "UNJAM_RELEASE", "indexer ticks " + indexerTicks);
            lastUnjam = gamepad1.b;
        }

        // ---------------- Launched balls ----------------
        velT[velN % velT.length] = t;
        velV[velN % velV.length] = flywheel;
        velN++;
        double flywheelTarget = robot.isLauncherOn() ? robot.launcherTarget() : 0;
        if (ballCounter.update(t, feeder.feeding(), flywheelTarget, flywheel)) {
            double launchVel = Double.NEGATIVE_INFINITY;
            for (int i = 0; i < Math.min(velN, velT.length); i++) {
                if (t - velT[i] <= 0.35) {
                    launchVel = Math.max(launchVel, velV[i]);
                }
            }
            ballsTotal++;
            row.ballLaunched(launchVel, ballTarget);
            diag.event("BALL", String.format(Locale.US, "ball=%d row_balls=%d launch_vel=%.0f target=%.0f pose_in=%.1f"
                            + " camera_in=%.1f cell=%s tags=%d battery=%.2f", ballsTotal, row.balls(), launchVel, ballTarget,
                    poseDist, camDist, cellName, cam == null ? 0 : cam.tagCount, robot.battery.getVoltage()));
        }

        diag.sample(robot, gamepad1, cam, feeder.feeding() ? "FEEDING" : (gamepad1.b ? "UNJAM" : ""));
        if (t - lastTelemetryT >= PpConstants.TELEMETRY_PERIOD_SEC) {
            lastTelemetryT = t;
            showTelemetry(poseMode, poseDist, camDist, cam, cellName, tableNow, flywheel, ready);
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

    private void saveRow(double poseDist, double camDist, HiveVision.Target cam, String cellName, double tableNow) {
        String refuse = row.refuseReason();
        if (refuse != null) {
            setStatus("NOT SAVED: " + refuse);
            gamepad1.rumble(600);
            diag.event("SAVE_REFUSED", refuse);
            return;
        }
        double actual = row.actualAvg(robot.launcherVelocity());
        String time = new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date());
        double rowSpeed = row.rowTarget();                     // what this row's balls were fired at
        String line = row.csvLine(time, String.valueOf(alliance), poseDist, camDist, cam == null ? 0 : cam.tagCount,
                cellName, rowSpeed, actual, robot.battery.getVoltage(), tableNow);
        String error = append(line);
        diag.event(error == null ? "SAVE" : "SAVE_FAILED", line + (error == null ? "" : " | " + error));
        if (error != null) {
            setStatus("SAVE FAILED: " + error);
            gamepad1.rumble(600);
            return;
        }
        savedRows.add(String.format(Locale.US, "%s in / %.0f t/s / IN %d of %d%s", Double.isNaN(poseDist) ? "?"
                        : String.format(Locale.US, "%.1f", poseDist), rowSpeed, row.count(ShotResults.Result.IN),
                row.total(), ""));
        String warn = ShotTableRow.distanceWarning(poseDist, camDist);
        setStatus("Row " + savedRows.size() + " SAVED" + (warn == null ? "" : " (warning: " + warn + ")"));
        row.clear();
        gamepad1.rumbleBlips(2);
    }

    /** Appends one line to /sdcard/BioBuzzLogs/shot_table.csv (header first if new); returns an error or null. */
    private static String append(String line) {
        File dir = new File(AppUtil.ROOT_FOLDER, "BioBuzzLogs");
        if (!dir.exists() && !dir.mkdirs()) {
            return "cannot create " + dir;
        }
        File file = new File(dir, "shot_table.csv");
        boolean header = !file.exists() || file.length() == 0;
        try (BufferedWriter out = new BufferedWriter(new FileWriter(file, true))) {
            if (header) {
                out.write(ShotTableRow.HEADER);
                out.newLine();
            }
            out.write(line);
            out.newLine();
            return null;
        } catch (IOException e) {
            return e.getMessage();
        }
    }

    private void applyFix(double now, HiveVision.Target s) {
        double[] fv = TagFix.floorVector(s.xIn, s.yIn, s.zIn, CAMERA_TILT_DEG);
        String before = cells.target().toString();
        tagFix.apply(now, pose, cells, s.cell.name(), s.tagCount, fv[0], fv[1], s.heightIn(), frameTime(s, now));
        if (!before.equals(cells.target().toString())) {
            diag.event("TARGET", "UP CELL now at " + cells.target() + " (" + s.cell + ")");
        }
        if (tagFix.event() != null) {
            diag.event("POSE_FIX", tagFix.event());
        }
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

    private void showTelemetry(boolean poseMode, double poseDist, double camDist, HiveVision.Target cam,
                               String cellName, double tableNow, double flywheel, boolean ready) {
        telemetry.clear();
        String warn = ShotTableRow.distanceWarning(poseDist, camDist);
        telemetry.addData("DIST pinpoint", Double.isNaN(poseDist) ? (poseMode ? "-" : "no pose (show the camera our CELL)")
                : String.format(Locale.US, "%.1f in", poseDist));
        telemetry.addData("DIST camera", cam == null ? "no camera" : String.format(Locale.US, "%.1f in (tags %d, %s)",
                camDist, cam.tagCount, cam.cell));
        telemetry.addData("DIFF", "%s%s", Double.isNaN(ShotTableRow.diff(poseDist, camDist)) ? "-"
                : String.format(Locale.US, "%.1f in", ShotTableRow.diff(poseDist, camDist)),
                warn == null ? "   (ok: save only when DIFF <= 3 in)" : "   ** " + warn + " **");
        telemetry.addData("SPEED", "%.0f target / %.0f actual   %s%s", speed, flywheel,
                !robot.isLauncherOn() ? "OFF (Y)" : ready ? "READY" : "not ready",
                gamepad1.right_bumper || feeder.feeding() ? "   (speed locked while firing)" : "");
        telemetry.addData("Table now", Double.isNaN(tableNow) ? "-" : String.format(Locale.US,
                "%.0f (AUTO_SPEED table at the pinpoint distance)", tableNow));
        telemetry.addData("Battery", "%.1f V", robot.battery.getVoltage());
        telemetry.addData("This row", "IN %d  SHORT %d  LONG %d  SIDE %d   (balls seen %d)%s",
                row.count(ShotResults.Result.IN), row.count(ShotResults.Result.SHORT),
                row.count(ShotResults.Result.LONG), row.count(ShotResults.Result.SIDE), row.balls(),
                row.mixedSpeed() ? "  SPEED CHANGED: LB+X to clear" : "");
        if (!Double.isNaN(row.rowTarget()) && Math.abs(row.rowTarget() - speed) > 0.5) {
            telemetry.addData("ROW SPEED", "%.0f (row) but speed is now %.0f: set it back, or save / LB+X clear",
                    row.rowTarget(), speed);
        }
        telemetry.addData("Target CELL", "%s  %s", cellName == null ? "?" : cellName,
                gamepad1.b ? "UNJAM" : String.format(Locale.US, "windmill %s%s", feeder.state(),
                        feeder.jams() > 0 ? " jams " + feeder.jams() : ""));
        int from = Math.max(0, savedRows.size() - SAVED_ROWS_SHOWN);
        for (int i = from; i < savedRows.size(); i++) {
            telemetry.addData("Saved " + (i + 1), savedRows.get(i));
        }
        if (statusTimer.seconds() < 4 && !status.isEmpty()) {
            telemetry.addData("Note", status);
        }
        String w = robot.launcherWarning();
        if (w != null) {
            telemetry.addData("WARNING", w);
        }
        telemetry.addData("Controls", "Y fly | Dpad U/D +-25 R/L +-10 | RB fire | B unjam | X aim | LB+Dpad"
                + " U LONG D SHORT L SIDE R IN | LB+X clear | Share SAVE");
    }

    private void setStatus(String s) {
        status = s;
        statusTimer.reset();
    }
}
