package org.firstinspires.ftc.teamcode.lr1.localization;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.auto.AutoField;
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
 *   D-pad L / R   turret target -30 / +30 deg (seek, soft limits 10 .. 350),  A = turret back to 180 (mark)
 *   B      turret stop (no seek)
 *
 * Shows: Pinpoint pose + velocity + health, turret angle, camera (state, fps, solve time), the last CELL sighting and
 * the robot pose it gives, the fusion verdict (BLENDED / SNAPPED / OUTLIER / REJECTED + why) and the counts, loop time.
 * CSV /sdcard/FIRST/lr1/loctest_*.csv: one row per sighting.
 */
@TeleOp(name = "LR1 Localization + AprilTag Test", group = "LR1 Test")
public class LR1LocalizationTest extends LinearOpMode {
    private static final double TURRET_KP = 0.01;

    @Override
    public void runOpMode() {
        LR1Hardware hw = new LR1Hardware(hardwareMap);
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
            telemetry.addLine("RUN: Y = resetToStart, D-pad L/R = turret -/+30, A = turret 180, B = turret stop");
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }

        CsvLog log = new CsvLog("loctest", "t", "cluster", "tags", "sx", "sy", "sz", "verdict", "reason", "measX",
                "measY", "residualIn", "heightIn", "rangeIn", "x", "y", "headingDeg", "turretDeg");
        ElapsedTime clock = new ElapsedTime();
        double turretTarget = 180;
        boolean seek = false;
        Sighting logged = null;
        double loopMsAvg = 0, lastLoop = clock.seconds(), lastScreen = -1;
        String msg = "";
        while (opModeIsActive()) {
            hw.refresh();
            double t = clock.seconds();
            loopMsAvg += ((t - lastLoop) * 1000 - loopMsAvg) * 0.05;
            lastLoop = t;
            loc.update();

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
                turretTarget = Math.max(10, turretTarget - 30);
                seek = true;
            }
            if (gamepad1.dpadRightWasPressed()) {
                turretTarget = Math.min(350, turretTarget + 30);
                seek = true;
            }
            if (gamepad1.aWasPressed()) {
                turretTarget = 180;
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
                show(loc, turret, turretTarget, seek, loopMsAvg, msg, log);
            }
        }
        turret.stop();
        log.close();
    }

    private void show(FusedLocalizer loc, Turret turret, double turretTarget, boolean seek, double loopMs, String msg,
                      CsvLog log) {
        FusionCore c = loc.core();
        telemetry.addData("Status", loc.status());
        telemetry.addData("Pose (Pedro)", "x %.2f  y %.2f in  heading %.1f deg  %s", loc.xIn(), loc.yIn(),
                Math.toDegrees(loc.headingRad()), loc.isHealthy() ? "HEALTHY" : "NOT HEALTHY: " + c.healthReason());
        telemetry.addData("Velocity", "vx %.1f  vy %.1f in/s  turn %.0f deg/s", loc.vxInPerS(), loc.vyInPerS(),
                Math.toDegrees(c.omega()));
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
}
