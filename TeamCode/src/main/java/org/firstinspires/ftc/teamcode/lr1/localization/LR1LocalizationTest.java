package org.firstinspires.ftc.teamcode.lr1.localization;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Turret;

import java.util.Locale;

/*
 * LR1 Localization + AprilTag Test (LOCALIZATION.md "On the robot"). The robot is pushed BY HAND (no drive motor).
 *
 *   INIT   LB = RED / BLUE,  X = turret is on the alignment mark -> zero it (turn it there by hand first)
 *   Y      resetToStart (robot on the start mark of the chosen alliance)
 *   X      zero the turret on the mark again
 *   D-pad L / R   turret target -30 / +30 deg (seek, soft limits -90 .. +90),  A = turret back to 0 (mark)
 *   B      turret stop (no seek)
 *
 * Shows: Pinpoint pose + velocity + health, turret angle, camera (state, fps, solve time), the last CELL sighting and
 * the robot pose it gives, the fusion verdict (BLENDED / SNAPPED / OUTLIER / REJECTED + why) and the counts, loop time.
 * CSV /sdcard/lr1/loctest_*.csv: one row per sighting; locvel_*.csv: one row per loop with the Pinpoint's raw
 * getVelX / getVelY, heading and the derivative of getPosX / getPosY (field frame by definition) - review 4 #7: drive
 * SIDEWAYS at a fixed heading (and again at another heading): if getVelX/Y are FIELD-frame they match d(pos)/dt at every
 * heading (the shot lead assumes that); if they are ROBOT-frame they differ by the heading.
 */
@TeleOp(name = "LR1 Localization + AprilTag Test", group = "LR1 Test")
public class LR1LocalizationTest extends LinearOpMode {
    private static final double TURRET_KP = 0.01;

    @Override
    public void runOpMode() {
        LR1Hardware hw = new LR1Hardware(hardwareMap);
        PoseSession.invalidate("LR1 Localization Test (it rewrites the Pinpoint pose)");
        FusedLocalizer loc = null;
        try {
            Turret turret = new Turret(hw.turret);
            loc = new FusedLocalizer(hw, turret, AutoField.Alliance.RED, true, true);   // camera opens during INIT
            runTest(hw, turret, loc);
        } finally {
            // review 1 Dec #9: the vision portal is closed and every device stopped on EVERY exit (also a crash)
            if (loc != null) {
                loc.close();
            }
            hw.stopAll();
        }
    }

    private void runTest(LR1Hardware hw, Turret turret, FusedLocalizer loc) {
        AutoField.Alliance alliance = AutoField.Alliance.RED;
        while (opModeInInit()) {
            hw.refresh();
            loc.update();
            if (gamepad1.leftBumperWasPressed()) {
                alliance = alliance == AutoField.Alliance.RED ? AutoField.Alliance.BLUE : AutoField.Alliance.RED;
                loc.setAlliance(alliance);
            }
            if (gamepad1.xWasPressed()) {
                turret.zeroOnMark(hw::refresh);
            }
            telemetry.addLine("LR1 LOCALIZATION + APRILTAG TEST - push the robot by hand");
            telemetry.addData("Alliance (LB)", alliance);
            telemetry.addData("Turret (X = zero on the mark)", turret.present()
                    ? (turret.zeroed() ? String.format(Locale.US, "zeroed, %.1f deg", turret.deg()) : "NOT zeroed")
                    : "missing");
            telemetry.addData("Missing devices", hw.missingText());
            telemetry.addData("Localizer", loc.status());
            telemetry.addLine("RUN: Y = resetToStart, D-pad L/R = turret -/+30, A = turret 0 (mark), B = turret stop");
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }

        CsvLog log = new CsvLog("loctest", "t", "cluster", "tags", "sx", "sy", "sz", "verdict", "reason", "measX",
                "measY", "residualIn", "heightIn", "rangeIn", "x", "y", "headingDeg", "turretDeg");
        CsvLog velLog = new CsvLog("locvel", "t", "headingDeg", "velX", "velY", "dPosXdt", "dPosYdt", "posX",
                "posY", "healthy");
        ElapsedTime clock = new ElapsedTime();
        double turretTarget = TurretMath.MARK_DEG;
        boolean seek = false;
        Sighting logged = null;
        VelCheck vel = new VelCheck();
        double loopMsAvg = 0, lastLoop = clock.seconds(), lastScreen = -1;
        String msg = "";
        while (opModeIsActive()) {
            hw.refresh();
            double t = clock.seconds();
            loopMsAvg += ((t - lastLoop) * 1000 - loopMsAvg) * 0.05;
            lastLoop = t;
            loc.update();
            vel.update(t, loc.pinpoint());
            velLog.row(t, vel.headingDeg, vel.velX, vel.velY, vel.dxdt, vel.dydt, vel.posX, vel.posY,
                    loc.isHealthy() ? 1 : 0);

            if (gamepad1.yWasPressed()) {
                loc.resetToStart();
                msg = "resetToStart " + alliance;
            }
            if (gamepad1.xWasPressed()) {
                turret.zeroOnMark(hw::refresh);
                seek = false;
                msg = "turret zeroed on the mark";
            }
            if (gamepad1.dpadLeftWasPressed()) {
                turretTarget = Math.max(TurretMath.MIN_DEG, turretTarget - 30);
                seek = true;
            }
            if (gamepad1.dpadRightWasPressed()) {
                turretTarget = Math.min(TurretMath.MAX_DEG, turretTarget + 30);
                seek = true;
            }
            if (gamepad1.aWasPressed()) {
                turretTarget = TurretMath.MARK_DEG;
                seek = true;
            }
            if (gamepad1.bWasPressed()) {
                seek = false;
            }
            if (seek) {
                turret.seek(t, turretTarget, TURRET_KP, false);
            } else {
                turret.stop();
            }

            Sighting s = loc.lastSighting();
            FusionCore.Decision d = loc.lastDecision();
            if (s != null && s != logged && d != null) {
                logged = s;
                log.row(t, s.name, s.tags, s.sx, s.sy, s.sz, d.verdict, d.reason, d.measX, d.measY, d.residualIn,
                        d.heightIn, d.rangeIn, loc.xIn(), loc.yIn(), Math.toDegrees(loc.headingRad()),
                        loc.core().turretDeg());
            }

            if (t - lastScreen >= 0.1) {
                lastScreen = t;
                show(loc, turret, turretTarget, seek, loopMsAvg, msg, log, vel);
            }
        }
        turret.stop();
        log.close();
        velLog.close();
    }

    private void show(FusedLocalizer loc, Turret turret, double turretTarget, boolean seek, double loopMs, String msg,
                      CsvLog log, VelCheck vel) {
        FusionCore c = loc.core();
        telemetry.addData("Status", loc.status());
        telemetry.addData("Pose (Pedro)", "x %.2f  y %.2f in  heading %.1f deg  %s", loc.xIn(), loc.yIn(),
                Math.toDegrees(loc.headingRad()), loc.isHealthy() ? "HEALTHY" : "NOT HEALTHY: " + c.healthReason());
        telemetry.addData("Velocity", "vx %.1f  vy %.1f in/s  turn %.0f deg/s", loc.vxInPerS(), loc.vyInPerS(),
                Math.toDegrees(c.omega()));
        telemetry.addData("Pinpoint vel (FIELD?)", "getVelX %.1f  getVelY %.1f in/s  heading %.0f deg | d(pos)/dt %.1f, %.1f  %s",
                vel.velX, vel.velY, vel.headingDeg, vel.dxdt, vel.dydt, vel.verdict());
        double[] st = StartPoses.forAlliance(loc.alliance());
        telemetry.addData("Start " + loc.alliance(), "(%.1f, %.1f, %.0f deg)  Y = reset here", st[0], st[1],
                Math.toDegrees(st[2]));
        telemetry.addData("Turret", turret.zeroed() ? String.format(Locale.US, "%.1f deg (target %.0f %s)",
                turret.deg(), turretTarget, seek ? "SEEK" : "stopped") : "NOT zeroed (X on the mark) - no camera fixes");
        TurretCamera cam = loc.camera();
        if (cam == null) {
            telemetry.addData("Camera", loc.cameraNote());
        } else {
            telemetry.addData("Camera", "%s  %.0f fps  frames %d  dets %d (single tags %d)  solve %d ms  %s",
                    cam.state(), cam.fps(), cam.frames(), cam.lastDetections(), cam.lastSingles(), cam.solveMs(),
                    cam.controlsNote());
        }
        Sighting s = loc.lastSighting();
        FusionCore.Decision d = loc.lastDecision();
        if (s != null && d != null) {
            CameraGeometry.Mount m = c.mount();
            telemetry.addData("Tag", "%s  %d tags  %.1f s ago  sensor (%.1f, %.1f, %.1f)  bearing %.1f deg",
                    s.name, s.tags, loc.lastDecisionAgeS(), s.sx, s.sy, s.sz,
                    CameraGeometry.bearingDeg(m, s.sx, s.sy, s.sz));
            telemetry.addData("Tag pose", "robot (%.2f, %.2f)  residual %.2f in  CELL height %.1f in  range %.0f in",
                    d.measX, d.measY, d.residualIn, d.heightIn, d.rangeIn);
            telemetry.addData("Verdict", d.toString());
        } else {
            telemetry.addData("Tag", "no CELL seen yet");
        }
        telemetry.addData("Fixes", "blended %d  snapped %d  outliers %d  rejected %d  Pinpoint writes %d",
                c.blended(), c.snapped(), c.outliers(), c.rejected(), loc.pinpointWrites());
        telemetry.addData("Loop", "%.1f ms", loopMs);
        telemetry.addData("Log", log.status());
        if (!msg.isEmpty()) {
            telemetry.addLine(">> " + msg);
        }
        telemetry.update();
    }

    /**
     * Pinpoint velocity frame check (review 4 #7): raw getVelX / getVelY vs the smoothed derivative of the position
     * (which IS the field frame). Pushed sideways at any fixed heading, a field-frame velocity points the same way as
     * d(pos)/dt; a robot-frame one is turned by the heading. Camera fixes write the position: check with no tag in view.
     */
    static final class VelCheck {
        double velX = Double.NaN, velY = Double.NaN, headingDeg = Double.NaN, posX = Double.NaN, posY = Double.NaN;
        double dxdt = Double.NaN, dydt = Double.NaN;
        private double lastT = Double.NaN, lastX = Double.NaN, lastY = Double.NaN;

        void update(double t, com.qualcomm.hardware.gobilda.GoBildaPinpointDriver pp) {
            if (pp == null) {
                return;
            }
            try {
                velX = pp.getVelX(DistanceUnit.INCH);
                velY = pp.getVelY(DistanceUnit.INCH);
                headingDeg = pp.getHeading(AngleUnit.DEGREES);
                posX = pp.getPosX(DistanceUnit.INCH);
                posY = pp.getPosY(DistanceUnit.INCH);
            } catch (RuntimeException e) {
                velX = velY = headingDeg = posX = posY = Double.NaN;
                return;
            }
            double dt = t - lastT;
            if (dt > 0.005 && dt < 0.2 && Double.isFinite(posX) && Double.isFinite(lastX)) {
                double rx = (posX - lastX) / dt, ry = (posY - lastY) / dt;
                dxdt = Double.isFinite(dxdt) ? dxdt + 0.2 * (rx - dxdt) : rx;
                dydt = Double.isFinite(dydt) ? dydt + 0.2 * (ry - dydt) : ry;
            }
            lastT = t;
            lastX = posX;
            lastY = posY;
        }

        /** angle between the raw velocity and d(pos)/dt while moving > 5 in/s */
        String verdict() {
            double a = Math.hypot(velX, velY), b = Math.hypot(dxdt, dydt);
            if (!(a > 5 && b > 5)) {
                return "(push the robot sideways > 5 in/s)";
            }
            double ang = Math.toDegrees(Math.abs(Math.atan2(velX * dydt - velY * dxdt, velX * dxdt + velY * dydt)));
            return ang < 15 ? String.format(Locale.US, "FIELD frame OK (%.0f deg apart)", ang)
                    : String.format(Locale.US, "!! %.0f deg apart - ROBOT frame? (heading %.0f)", ang, headingDeg);
        }
    }
}