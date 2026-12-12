package org.firstinspires.ftc.teamcode.lr1.bench;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.localization.LR1Localizer;
import org.firstinspires.ftc.teamcode.lr1.localization.PoseSession;
import org.firstinspires.ftc.teamcode.lr1.logic.HoldToConfirm;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotBook;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Turret;
import org.firstinspires.ftc.teamcode.lr1.teleop.FieldConstants;
import org.firstinspires.ftc.teamcode.lr1.teleop.LocalizerProvider;
import org.firstinspires.ftc.teamcode.lr1.teleop.ShotSolver;
import org.firstinspires.ftc.teamcode.lr1.teleop.TeleOpConfig;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

/**
 * SHOT TABLE BUILDER from a BROWSER (10 Dec): http://192.168.43.1:8080/dash -> Configuration -> ShotTableWeb. Run it
 * from the DRIVER HUB (its STOP is the emergency stop). The drive wheels are loose (FLOAT): push the robot by hand.
 * <p>
 * Start: robot on the start mark (13 Dec: REAR on the audience wall, intake + turret camera toward the HIVE). INIT: HOLD X
 * = turret zero on the mark (if it has none), HOLD A with the robot still = Pinpoint recalibration + start pose. Then
 * START, push the robot to a spot, aim (turn the robot, or AIM_TURRET), FIRE (RB / FIRE +1) and change RPM until it
 * scores. SAVE (A / SAVE +1) writes the spot: Pedro pose, table distance to the CELL, RPM, MADE / SHOTS, NOTE.
 * UNDO (HOLD B / UNDO +1) removes the last one, RESET_POSE (HOLD Y / +1) = back on the start mark, CLEAR (X / +1) =
 * clear an indexer / collector JAM. SHOT RESULT (11 Dec): LT + D-PAD or gamepad2 D-PAD marks the last shot HIGH (up) /
 * IN (right) / LOW (down) / SIDE (left) in the log's "mark" column. D-PAD (gamepad1, 11 Dec): up / down = RPM +-25, right / left = +-5 (with USE_TABLE_RPM: the
 * trim); a value saved on the dashboard replaces it. The pose of an earlier OpMode is never trusted: HOLD A here (or HOLD Y later).
 * <p>
 * Files on the Control Hub ({@code /sdcard/lr1/}): {@code shot_points.csv} (every saved spot, kept between runs)
 * and {@code shot_table_built.txt} (the worked spots binned into DISTANCE_IN / RPM lines for ShotTableData).
 */
@Config("ShotTableWeb")
@TeleOp(name = "LR1 Shot Table Builder (web)", group = "LR1 Bench")
public class LR1BenchShotTableWeb extends LinearOpMode {
    /** RED / BLUE - read at INIT (re-INIT to change) */
    public static String ALLIANCE = "RED";
    /** AUDIENCE / REAR CELL */
    public static String CELL = "AUDIENCE";
    /** flywheel target, used when USE_TABLE_RPM is false */
    public static double RPM = 2600;
    /** true = RPM from today's shot table at the measured distance (+ RPM_TRIM) */
    public static boolean USE_TABLE_RPM = false;
    public static double RPM_TRIM = 0;
    /** turret follows the CELL (only with a turret zero) */
    public static boolean AIM_TURRET = false;
    /** AIM_TURRET: FIRE / RB only with the turret within this of the CELL direction (= the TeleOp's AimGate) */
    static final double AIM_TOL_DEG = 2.0;
    /** an aim error must last this long to block / be gone this long to allow (the TeleOp's AimGate hold) */
    static final double AIM_HOLD_S = 0.2;
    private final AimBlock aimBlock = new AimBlock(AIM_HOLD_S);
    /** round 5: auto-aim was on last loop / the wanted bearing last loop (a jump > AIM_TOL_DEG re-blocks) */
    private boolean lastAutoAim = false;
    private double lastWantedDeg = Double.NaN;

    /**
     * Review 13 Dec (rounds 4 + 5): time filter on {@link #aimInhibit}. A hard reason (no solution, untrusted / faulted
     * turret, CELL out of reach) blocks at once; an "aim error" blocks at once too, EXCEPT while a feed is already in
     * progress ({@code feeding}): then only after {@code holdS} in a row (one loop of jitter never aborts a volley).
     * Once blocked, shooting is allowed again only after {@code holdS} with no reason. Starts blocked ("not aimed
     * yet"); {@link #reset} = blocked again (auto-aim switched on, the wanted bearing jumped).
     */
    static final class AimBlock {
        private final double holdS;
        private String blocked = "not aimed yet";
        private double badSince = Double.NaN, okSince = Double.NaN;

        AimBlock(double holdS) {
            this.holdS = holdS;
        }

        /** blocked until aimed again for holdS */
        void reset(String why) {
            blocked = why;
            badSince = Double.NaN;
            okSince = Double.NaN;
        }

        /** @return the block reason now (null = may shoot) */
        String update(double t, String reason, boolean feeding) {
            if (reason == null) {
                badSince = Double.NaN;
                if (blocked != null) {
                    if (Double.isNaN(okSince)) {
                        okSince = t;
                    }
                    if (t - okSince >= holdS - 1e-9) {
                        blocked = null;
                    }
                }
                return blocked;
            }
            okSince = Double.NaN;
            if (!reason.startsWith("aim error")) {
                blocked = reason;
                badSince = Double.NaN;
                return blocked;
            }
            if (blocked != null || !feeding) {
                blocked = reason;
                badSince = Double.NaN;
                return blocked;
            }
            if (Double.isNaN(badSince)) {
                badSince = t;
            }
            if (t - badSince >= holdS - 1e-9) {
                blocked = reason;
            }
            return blocked;
        }
    }

    /**
     * Review 13 Dec: why a volley must not start / go on in auto-aim mode (null = it may): no aim solution, no TRUSTED
     * fault-free turret angle (the caller passes NaN without zeroTrusted() or with a guard fault, e.g. a JUMP), the CELL outside the turret's reach (the legal position is not the wanted direction, e.g. +80 deg with a
     * bearing of -100 deg: the turret would sit at +90, 170 deg off), or the turret not on it yet. Manual aim (the robot
     * is turned by hand) is never blocked.
     */
    static String aimInhibit(boolean autoAim, double wantedDeg, double turretDeg, double tolDeg) {
        if (!autoAim) {
            return null;
        }
        if (!Double.isFinite(wantedDeg)) {
            return "no aim solution (pose / CELL)";
        }
        if (!Double.isFinite(turretDeg)) {
            return "turret angle not trusted (no zero or a turret fault)";
        }
        double legal = TurretMath.legalAim(wantedDeg, turretDeg);
        if (Math.abs(TurretMath.wrap180(legal - wantedDeg)) > tolDeg) {
            return String.format(Locale.US, "CELL out of turret reach (bearing %.0f deg, turret range %s) - turn the robot",
                    TurretMath.toRange(wantedDeg), TurretMath.rangeText());
        }
        double err = TurretMath.wrap180(wantedDeg - turretDeg);
        if (Math.abs(err) > tolDeg) {
            return String.format(Locale.US, "aim error %.1f deg > %.1f", Math.abs(err), tolDeg);
        }
        return null;
    }
    /** turret camera on the dashboard's Camera view (frames per second; 0 = off, read at INIT) */
    public static double CAMERA_FPS = 5;
    public static double COLLECTOR_POWER = 0.8;
    public static double INDEXER_HOLD_POWER = 0.4;
    public static double INDEXER_FEED_POWER = 0.9;
    public static double KICKER_POWER = 1.0;
    /** RB: kicker spins up this long (s) with the gate LOCKED before it drops (0 = all at once) */
    public static double KICKER_LEAD_S = ShootRig.KICKER_LEAD_S;
    public static double OPEN_S = 2.0;
    /** 0 = jump (as MANUAL); try 60 if the gate does not move */
    public static double GATE_SPEED_DEG_S = 0;
    public static boolean RUN = true;
    /** true = no drop gate (only if LR83 is broken): gate servo off, kicker always on, indexer only on FIRE. Read at START */
    public static boolean NO_GATE = false;
    /** true = gate unlocked + indexer feeding, as holding RB (false = locks again) */
    public static boolean UNLOCK = false;
    /** NO_GATE only: true = the indexer feeds non-stop whenever the flywheel is at speed (false = only on FIRE / RB) */
    public static boolean FEED = false;
    /** what to write with the next SAVE: balls in / balls shot (SHOTS 0 = "this RPM worked") and a note */
    public static int MADE = 0;
    public static int SHOTS = 0;
    public static String NOTE = "";
    /** table: spots closer than this are averaged into one row (in); a spot "worked" at MADE / SHOTS >= this */
    public static double BIN_IN = 3.0;
    public static double MIN_MADE_FRACTION = 0.75;
    /** +1 and save = the button */
    public static int FIRE = 0;
    public static int ABORT = 0;
    public static int CLEAR = 0;
    public static int SAVE = 0;
    public static int UNDO = 0;
    public static int RESET_POSE = 0;

    static final String POINTS_FILE = "shot_points.csv", TABLE_FILE = "shot_table_built.txt";

    private ShotBook book;
    private File pointsFile, tableFile;
    private String lastSaved = "-", fileStatus = "";
    /** the dashboard's BIN_IN / MIN_MADE_FRACTION, read each loop (the static fields never change here) */
    private double binIn = BIN_IN, minFraction = MIN_MADE_FRACTION;
    /** false after a failed / partial load: a rewrite would drop the spots it could not read */
    private boolean writeAllowed = true;

    @Override
    public void runOpMode() {
        Telemetry tm = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        tm.setMsTransmissionInterval(100);
        LR1Hardware hw = new LR1Hardware(hardwareMap);
        WebCfg cfg = new WebCfg("ShotTableWeb");
        FieldConstants.Alliance alliance = "BLUE".equalsIgnoreCase(cfg.str("ALLIANCE", ALLIANCE).trim())
                ? FieldConstants.Alliance.BLUE : FieldConstants.Alliance.RED;
        Turret turret = new Turret(hw.turret);
        LR1Localizer loc = null;
        ShootRig rig = null;
        book = new ShotBook();
        pointsFile = new File(CsvLog.dir(), POINTS_FILE);
        tableFile = new File(CsvLog.dir(), TABLE_FILE);
        boolean loadOk = true;
        try {
            int n = book.load(pointsFile);
            fileStatus = "loaded " + n + " spots from " + pointsFile
                    + (book.skipped() > 0 ? "  !! " + book.skipped() + " unreadable lines - SAVE / UNDO disabled" : "");
            loadOk = book.skipped() == 0;
        } catch (IOException | RuntimeException e) {
            fileStatus = "!! cannot read " + pointsFile + " (" + e.getMessage() + ") - SAVE / UNDO disabled";
            loadOk = false;
        }
        writeAllowed = loadOk;
        // review: PoseSession is per app process - a pose set in an earlier OpMode (robot since carried) is not trusted
        PoseSession.invalidate("Shot Table Builder INIT: HOLD A on the start mark");
        try {
            loc = LocalizerProvider.create(hw, turret, alliance);
            HoldToConfirm zeroHold = new HoldToConfirm(1.0), poseHold = new HoldToConfirm(1.0);
            cameraFps = cfg.num("CAMERA_FPS", CAMERA_FPS);
            while (opModeInInit()) {
                hw.refresh();
                loc.update();
                startStream(loc, cameraFps);
                double now = getRuntime();
                if (zeroHold.update(now, gamepad1.x || gamepad2.x, !turret.zeroed() && Math.abs(turret.velDegS()) < 2)) {
                    turret.zeroOnMark(hw::refresh);
                }
                double v = Math.hypot(loc.vxInPerS(), loc.vyInPerS());
                if (poseHold.update(now, gamepad1.a || gamepad2.a, !Double.isFinite(v) || v < 1.0)) {
                    loc.calibrateAtStart();
                    PoseSession.markValid("start mark confirmed in the Shot Table Builder INIT");
                }
                tm.addLine("SHOT TABLE BUILDER " + alliance + " - robot on the start mark (REAR on the audience wall, intake toward the HIVE)");
                tm.addLine("HOLD X 1 s = turret zero on the mark.  HOLD A 1 s (robot still) = start pose.  Then START.");
                tm.addData("Turret", turret.zeroed() ? "zeroed" : "NOT ZEROED (AIM_TURRET will not move it)");
                tm.addData("Pose", "%.1f, %.1f in  %.0f deg  %s  %s", loc.xIn(), loc.yIn(),
                        Math.toDegrees(loc.headingRad()), loc.isHealthy() ? "healthy" : "UNHEALTHY",
                        PoseSession.valid() ? "set" : "NOT SET - HOLD A");
                tm.addData("Localizer", loc.status());
                tm.addData("File", fileStatus);
                tm.addData("Camera", streamNote);
                tm.addData("Not configured", hw.missingText());
                tm.update();
            }
            if (isStopRequested()) {
                return;
            }
            for (DcMotorEx m : new DcMotorEx[]{hw.fl, hw.fr, hw.bl, hw.br}) {
                if (m != null) {
                    m.setPower(0);
                    m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // pushed by hand
                }
            }
            rig = new ShootRig(hw, cfg);
            run(hw, cfg, alliance, turret, loc, rig, tm);
        } finally {
            if (rig != null) {
                rig.shutdown();
            } else {
                hw.stopAll(false);
            }
            if (turret.zeroed() && turret.present()) {   // keep the turret zero for the next OpMode (as the TeleOp)
                boolean interrupted = Thread.interrupted();
                interrupted |= turret.settleAndRemember(hw::refresh, 0.3);
                if (interrupted) {
                    Thread.currentThread().interrupt();
                }
            }
            if (streamOn) {
                try {
                    FtcDashboard.getInstance().stopCameraStream();
                } catch (RuntimeException ignored) {
                    // the dashboard is gone: nothing to stop
                }
            }
            if (loc != null) {
                loc.close();
            }
        }
    }

    private void run(LR1Hardware hw, WebCfg cfg, FieldConstants.Alliance alliance, Turret turret, LR1Localizer loc,
                     ShootRig rig, Telemetry tm) {
        TeleOpConfig tcfg = new TeleOpConfig();
        ShotTable table = ShotTable.lr1();
        ShotSolver solver = new ShotSolver();
        WebCfg.Counter save = new WebCfg.Counter(cfg, "SAVE", 0), undo = new WebCfg.Counter(cfg, "UNDO", 0),
                reset = new WebCfg.Counter(cfg, "RESET_POSE", 0);
        HoldToConfirm undoHold = new HoldToConfirm(1.0), resetHold = new HoldToConfirm(1.0);
        rig.log("shottable");
        ElapsedTime clock = new ElapsedTime();
        rig.start(clock.seconds());
        double volts = hw.volts(), heldRpm = Double.NaN;
        boolean lastA = gamepad1.a || gamepad2.a;      // A still held from INIT's HOLD A is not a SAVE
        // D-pad RPM: up / down = +-25, right / left = +-5 (RPM mode: the RPM; table mode: the trim). A new value
        // saved on the dashboard replaces the D-pad value, so whichever was changed last wins.
        double dashRpm = cfg.num("RPM", RPM), padRpm = dashRpm;
        double dashTrim = cfg.num("RPM_TRIM", RPM_TRIM), padTrim = dashTrim;
        int lastPad = 0, lastMarkPad = 0;
        int loop = 0;
        while (opModeIsActive()) {
            boolean readOk = hw.refreshBulk() || hw.bulkOk(hw.indexer);
            double t = clock.seconds();
            if (loop++ % 10 == 0) {
                volts = hw.volts();
            }
            loc.update();
            startStream(loc, cameraFps);                   // the camera may open only after START
            binIn = cfg.num("BIN_IN", BIN_IN);
            minFraction = cfg.num("MIN_MADE_FRACTION", MIN_MADE_FRACTION);
            FieldConstants.Cell cellSel = "REAR".equalsIgnoreCase(cfg.str("CELL", CELL).trim())
                    ? FieldConstants.Cell.REAR : FieldConstants.Cell.AUDIENCE;
            FieldConstants.Pose cell = FieldConstants.cell(alliance, cellSel);
            boolean poseOk = loc.isHealthy() && PoseSession.valid();
            solver.solve(loc.xIn(), loc.yIn(), loc.headingRad(), 0, 0, 0, cell, table, tcfg, 0);
            double dist = solver.valid ? solver.realDistanceIn : Double.NaN;
            double tableRpm = Double.isFinite(dist) ? table.rpmAt(dist) : Double.NaN;

            // table RPM: rounded to 25 (pose noise would change the target every loop, and a new target resets "at
            // speed"), and frozen during a volley
            double cfgRpm = cfg.num("RPM", RPM), cfgTrim = cfg.num("RPM_TRIM", RPM_TRIM);
            if (cfgRpm != dashRpm) {
                dashRpm = cfgRpm;
                padRpm = cfgRpm;
            }
            if (cfgTrim != dashTrim) {
                dashTrim = cfgTrim;
                padTrim = cfgTrim;
            }
            boolean tableMode = cfg.bool("USE_TABLE_RPM", USE_TABLE_RPM);
            // shot result: gamepad2 D-pad, or gamepad1 LT held + D-pad (up = HIGH, right = IN, down = LOW, left = SIDE)
            boolean lt = gamepad1.left_trigger > 0.5;
            int markPad = markCode(gamepad2.dpad_up || lt && gamepad1.dpad_up, gamepad2.dpad_down || lt && gamepad1.dpad_down,
                    gamepad2.dpad_right || lt && gamepad1.dpad_right, gamepad2.dpad_left || lt && gamepad1.dpad_left);
            if (markPad != 0 && lastMarkPad == 0) {
                rig.mark(MARKS[markPad]);
            }
            lastMarkPad = markPad;
            int pad = lt ? 0 : padStep(gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_right, gamepad1.dpad_left);
            if (pad != 0 && lastPad == 0) {               // one step per press
                if (tableMode) {
                    padTrim = Math.max(-1000, Math.min(1000, padTrim + pad));
                } else {
                    padRpm = Math.max(0, Math.min(LR1Config.SHOOTER_MAX_RPM, padRpm + pad));
                }
            }
            lastPad = pad;

            double rpm;
            if (!tableMode) {
                rpm = padRpm;
                heldRpm = Double.NaN;
            } else if (rig.window.busy() && Double.isFinite(heldRpm)) {
                rpm = heldRpm;
            } else {
                rpm = poseOk && Double.isFinite(tableRpm)
                        ? Math.round((tableRpm + padTrim) / 25.0) * 25.0 : 0;
                heldRpm = rpm;
            }
            boolean autoAim = cfg.bool("AIM_TURRET", AIM_TURRET);
            // review 13 Dec (round 4): the turret FIRST - its guard checks THIS loop's encoder sample (JUMP / LIMIT)
            // before the aim check below may authorize a feed on it
            if (autoAim && turret.zeroed() && poseOk && solver.valid) {
                turret.seek(t, TurretMath.legalAim(solver.turretWantedDeg, turret.deg()), tcfg.turretKp,
                        loop % 5 == 0);
            } else if (turret.present()) {
                turret.drive(t, 0, false);
            }
            // review 13 Dec: in auto-aim mode no FIRE / RB volley unless the turret really points at the CELL (a 2 deg
            // aim error must last 0.2 s to block - as the TeleOp's AimGate, no abort on one loop of jitter)
            double wantedNow = solver.valid && poseOk ? solver.turretWantedDeg : Double.NaN;
            if (autoAim && !lastAutoAim) {
                aimBlock.reset("auto-aim just switched on - aiming");
            } else if (autoAim && Double.isFinite(wantedNow) && Double.isFinite(lastWantedDeg)
                    && Math.abs(TurretMath.wrap180(wantedNow - lastWantedDeg)) > AIM_TOL_DEG) {
                aimBlock.reset("the CELL bearing jumped - aiming");
            }
            lastAutoAim = autoAim;
            lastWantedDeg = wantedNow;
            rig.fireInhibit = aimBlock.update(t, aimInhibit(autoAim, wantedNow,
                    turret.zeroTrusted() && !turret.guard().faulted() ? turret.deg() : Double.NaN, AIM_TOL_DEG),
                    rig.feeding());
            rig.update(t, volts, rpm, readOk, gamepad1.right_bumper || gamepad2.right_bumper,
                    gamepad1.left_bumper || gamepad2.left_bumper, gamepad1.x || gamepad2.x);

            // ---- buttons ----
            boolean a = gamepad1.a || gamepad2.a;
            if (save.changed() | (a && !lastA)) {
                saveSpot(cfg, alliance, cellSel, loc, dist, rig.rpmTarget, tableRpm, poseOk);
            }
            lastA = a;
            if ((undo.changed() | undoHold.update(t, gamepad1.b || gamepad2.b, true)) && writeAllowed) {
                ShotBook.Point p = book.removeLast();
                lastSaved = p == null ? "UNDO: nothing to remove" : "UNDO removed " + describe(p);
                write();
            }
            if (reset.changed() | resetHold.update(t, gamepad1.y || gamepad2.y, true)) {
                loc.resetToStart();
                PoseSession.markValid("start mark (Shot Table Builder RESET_POSE)");
                lastSaved = "pose reset to the start mark";
            }

            if (loop % 4 == 0) {
                tm.addLine("HOLD RB = shoot (release locks)  FIRE +1 = timed volley  LB / ABORT = stop  A / SAVE = save spot  HOLD B = undo  HOLD Y = pose reset  X = clear JAM  DPAD up/down = RPM +-25, right/left = +-5");
                tm.addLine("SHOT RESULT: LT + DPAD (or gamepad2 DPAD): up = HIGH, right = IN, down = LOW, left = SIDE");
                tm.addData("RPM SET", tableMode
                        ? String.format(Locale.US, "%.0f  (table %.0f + trim %+.0f; D-pad changes the trim)", rig.rpmTarget, tableRpm, padTrim)
                        : String.format(Locale.US, "%.0f  (D-pad / dashboard RPM; dashboard shows %.0f)", padRpm, dashRpm));
                tm.addData("Pose", "%.1f, %.1f in  %.0f deg  %s", loc.xIn(), loc.yIn(), Math.toDegrees(loc.headingRad()),
                        poseOk ? "ok" : "!! NOT TRUSTED - SAVE refused");
                tm.addData("CELL " + cellSel, "distance %.1f in  (table %s)  table RPM %.0f", dist,
                        solver.valid && table.inRange(dist) ? "in range" : "OUTSIDE", tableRpm);
                tm.addData("Aim", "turret wants %.0f deg, turret now %s", solver.turretWantedDeg,
                        turret.zeroed() ? String.format(Locale.US, "%.0f deg", turret.deg()) : "? (no zero)");
                if (rig.fireInhibit != null) {
                    tm.addLine("!! FIRE / RB BLOCKED: " + rig.fireInhibit);
                }
                rig.telemetry(tm);
                tm.addData("Next SAVE", "RPM %.0f  MADE %d / SHOTS %d  note '%s'", rig.rpmTarget,
                        cfg.integer("MADE", MADE), cfg.integer("SHOTS", SHOTS), cfg.str("NOTE", NOTE));
                tm.addData("Last", lastSaved);
                tm.addData("Spots", "%d saved  %s", book.size(), fileStatus);
                tm.addData("Camera", streamNote);
                List<ShotBook.Row> rows = book.table(binIn, minFraction, alliance.name(), cellSel.name());
                tm.addData("Table", ShotBook.javaArrays(rows).replace('\n', ' '));
                tm.addData("Battery", "%.1f V", volts);
                tm.update();
            }
        }
    }

    /** D-pad step: up +25, down -25, right +5, left -5; 0 = none or more than one pressed */
    static final String[] MARKS = {"", "HIGH", "IN", "LOW", "SIDE"};

    /** 1 HIGH (up), 2 IN (right), 3 LOW (down), 4 SIDE (left); 0 = none or more than one */
    static int markCode(boolean up, boolean down, boolean right, boolean left) {
        int n = (up ? 1 : 0) + (down ? 1 : 0) + (right ? 1 : 0) + (left ? 1 : 0);
        if (n != 1) return 0;
        return up ? 1 : right ? 2 : down ? 3 : 4;
    }

    static int padStep(boolean up, boolean down, boolean right, boolean left) {
        int n = (up ? 1 : 0) + (down ? 1 : 0) + (right ? 1 : 0) + (left ? 1 : 0);
        if (n != 1) {
            return 0;
        }
        return up ? 25 : down ? -25 : right ? 5 : -5;
    }

    private boolean streamOn = false;
    private double cameraFps = 0;
    String streamNote = "camera stream off";

    /** the turret camera's frames to the dashboard's Camera view, once the camera is open (INIT) */
    private void startStream(LR1Localizer loc, double fps) {
        if (streamOn || fps <= 0) {
            return;
        }
        LR1Localizer l = loc instanceof org.firstinspires.ftc.teamcode.lr1.teleop.FallbackLocalizer
                ? ((org.firstinspires.ftc.teamcode.lr1.teleop.FallbackLocalizer) loc).active() : loc;
        org.firstinspires.ftc.teamcode.lr1.localization.TurretCamera cam =
                l instanceof org.firstinspires.ftc.teamcode.lr1.localization.FusedLocalizer
                        ? ((org.firstinspires.ftc.teamcode.lr1.localization.FusedLocalizer) l).camera() : null;
        if (cam == null) {
            streamNote = "no camera (Pinpoint only)";
            return;
        }
        if (!cam.streaming()) {
            streamNote = "camera " + cam.state();
            return;
        }
        try {
            FtcDashboard.getInstance().startCameraStream(cam.portal(), fps);
            streamOn = true;
            streamNote = String.format(Locale.US, "on the dashboard Camera view, %.0f fps", fps);
        } catch (RuntimeException e) {
            streamNote = "camera stream failed: " + e.getMessage();
        }
    }

    private void saveSpot(WebCfg cfg, FieldConstants.Alliance alliance, FieldConstants.Cell cell, LR1Localizer loc,
                          double dist, double rpm, double tableRpm, boolean poseOk) {
        if (!writeAllowed) {
            lastSaved = "!! SAVE refused: the points file was not read completely (fix it on the hub, re-INIT)";
            return;
        }
        if (!poseOk || !Double.isFinite(dist)) {
            lastSaved = "!! SAVE refused: the pose is not trusted (HOLD Y on the start mark)";
            return;
        }
        if (rpm <= 0) {
            lastSaved = "!! SAVE refused: flywheel RPM is 0";
            return;
        }
        ShotBook.Point p = new ShotBook.Point();
        p.time = new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date());
        p.alliance = alliance.name();
        p.cell = cell.name();
        p.x = loc.xIn();
        p.y = loc.yIn();
        p.headingDeg = Math.toDegrees(loc.headingRad());
        p.distIn = dist;
        p.rpm = rpm;
        p.made = cfg.integer("MADE", MADE);
        p.shots = cfg.integer("SHOTS", SHOTS);
        p.tableRpm = tableRpm;
        p.pose = loc.status();
        p.note = cfg.str("NOTE", NOTE);
        book.add(p);
        lastSaved = "SAVED " + describe(p);
        write();
    }

    private static String describe(ShotBook.Point p) {
        return String.format(Locale.US, "%.1f in @ %.0f RPM (%d/%d)", p.distIn, p.rpm, p.made, p.shots);
    }

    /** the whole points file and the table file, after every SAVE / UNDO */
    private void write() {
        try {
            book.save(pointsFile);
            StringBuilder sb = new StringBuilder("// LR1 Shot Table Builder ")
                    .append(new SimpleDateFormat("yyyy-MM-dd HH:mm", Locale.US).format(new Date()))
                    .append(" - worked spots (MADE / SHOTS >= ").append(minFraction).append("), ")
                    .append(binIn).append(" in bins. Paste into ShotTableData.\n");
            for (String a : new String[]{"RED", "BLUE"}) {
                for (String c : new String[]{"AUDIENCE", "REAR"}) {
                    List<ShotBook.Row> rows = book.table(binIn, minFraction, a, c);
                    if (!rows.isEmpty()) {
                        sb.append("\n// ").append(a).append(' ').append(c).append('\n')
                                .append(ShotBook.javaArrays(rows)).append('\n');
                    }
                }
            }
            sb.append("\n// all alliances / CELLs together\n")
                    .append(ShotBook.javaArrays(book.table(binIn, minFraction, null, null))).append('\n');
            try (FileWriter w = new FileWriter(tableFile)) {
                w.write(sb.toString());
            }
            fileStatus = "written " + pointsFile.getName() + " + " + tableFile.getName();
        } catch (IOException | RuntimeException e) {
            fileStatus = "!! cannot write: " + e.getMessage();
        }
    }
}
