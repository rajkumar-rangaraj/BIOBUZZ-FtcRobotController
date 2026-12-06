package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration;
import org.firstinspires.ftc.teamcode.lr1.subsystems.ProtectedMotor;
import org.firstinspires.ftc.teamcode.lr1.teleop.DriverMapLogic;
import org.firstinspires.ftc.teamcode.lr1.teleop.TeleOpConfig;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/*
 * Review round 20: the KNOWN-CLEAR pit calibration of the intake rollers. The driver map's STACK EMPTY may clear
 * "balls may be inside" ONLY against this calibration (the robot cannot prove by itself that its rollers ran empty).
 * Run it with the rollers checked EMPTY before matches and after any roller change (belts, rollers, motor, gearing).
 *
 *   A   measure: from rest, the rollers run IN at the gentle-pull power and at the RT power, 2 s each (1.5 s rest
 *       between): free current, free speed (SIGNED), dead time, spin-up time constant and spin-up current per unit
 *       of speed deficit
 *   B   save roller_cal.json in CsvLog.dir() (AppUtil.ROOT_FOLDER/lr1 = /storage/emulated/0/lr1 = /sdcard/lr1;
 *       written to a temp file, synced, renamed over the old one) - refused outside the bench anchors
 *       (TeleOpConfig.rollerFreeAmpsMax / rollerFreeSpeedMinFrac: a ball or drag in the rollers), with a negative
 *       speed (reversed encoder / motor direction), without both powers, or when at the gentle-pull power the
 *       highest current READ comes within rollerTaperMarginA of the MotorGuard taper or the guard tapered.
 *       A failed rename keeps the old file (NOT SAVED).
 *
 * The rollers run through ProtectedMotor (their MotorGuard): a stall stops the run ("rollers blocked").
 */
@TeleOp(name = "LR1 Roller Calibrate (rollers EMPTY)", group = "LR1 Bench")
public class LR1RollerCalibrate extends LR1BenchBase {
    private static final double RUN_S = 2.0, REST_S = 1.5;
    private String abortReason = "";

    @Override
    protected void runBench() {
        if (!setUp("LR1 Roller Calibrate", LR1Config.ROLLERS)) {
            return;
        }
        TeleOpConfig cfg = new TeleOpConfig();
        double[] powers = {cfg.feedRollerPower, DriverMapLogic.DEFAULT_ROLLER_IN_POWER};
        File file = new File(CsvLog.dir(), RollerCalibration.FILE_NAME);
        showIntro("LR1 Roller Calibrate (rollers EMPTY)",
                "CHECK: NO ball in or at the rollers / intake mouth, nothing rubbing.",
                "Rollers free to turn, hands clear. START, then A = measure (~8 s), B = save.",
                "Run before matches and after any roller change.");
        RollerCalibration cal = null;
        String status = "A = measure";
        List<String> lines = new ArrayList<>();
        gamepad1.aWasPressed();
        gamepad1.bWasPressed();
        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) {
                lines.clear();
                List<RollerCalibration.Entry> list = new ArrayList<>();
                String err = null;
                for (double p : powers) {
                    RollerCalibration.Entry e = measure(p);
                    if (e == null) {
                        err = String.format(Locale.US, "power %.2f: run aborted (%s)", p, abortReason);
                        break;
                    }
                    list.add(e);
                    lines.add(String.format(Locale.US,
                            "power %.2f: %.2f A, %.0f t/s, dead %.3f s, tau %.3f s, spin %.2f A, peak %.2f A",
                            e.power, e.amps, e.vel, e.deadS, e.tauS, e.spinK, e.peakA));
                }
                cal = err == null ? new RollerCalibration(System.currentTimeMillis(), list) : null;
                String why = err != null ? err : DriverMapLogic.validateCalibration(cal, cfg);
                if (why != null) {
                    cal = null;
                }
                status = why == null ? "OK - B = save" : "NOT USABLE: " + why;
            }
            if (gamepad1.bWasPressed()) {
                if (cal == null) {
                    status = "nothing valid to save - A = measure (rollers EMPTY)";
                } else {
                    try {
                        RollerCalibration toSave = cal;
                        toSave.save(file, c -> DriverMapLogic.validateCalibration(c, cfg));
                        status = "SAVED " + file.getPath();
                    } catch (Exception ex) {
                        status = "SAVE FAILED: " + ex.getMessage();
                    }
                }
            }
            telemetry.addLine("LR1 Roller Calibrate - rollers must be EMPTY");
            for (String l : lines) {
                telemetry.addLine(l);
            }
            telemetry.addLine(status);
            telemetry.addLine("A = measure   B = save");
            telemetry.update();
            sleep(20);
        }
    }

    /** from rest: REST_S off, then RUN_S at the power; null when aborted / stopped by the guard */
    private RollerCalibration.Entry measure(double power) {
        ProtectedMotor rollers = new ProtectedMotor(LR1Config.ROLLERS, hw.rollers);
        rollers.freshen = hw::refresh;                         // the speed read together with the current
        rollers.stop();
        pause(REST_S, String.format(Locale.US, "rollers at rest (%.2f next) ...", power));
        RollerCalibration.Run run = new RollerCalibration.Run(power);
        ElapsedTime on = new ElapsedTime();
        boolean first = true;
        int skewed = 0;
        abortReason = "rollers blocked / stopped";
        try {
            while (opModeIsActive() && on.seconds() < RUN_S) {
                hw.refresh();
                double t = on.seconds();
                double out = rollers.set(t, power, true);
                if (!first) {
                    // read BEFORE this write, under the power applied since the last loop; its age from the read
                    // and command stamps (as in the TeleOp); the speed SIGNED (a reversed encoder is refused)
                    run.add(rollers.lastAmpsT() - rollers.lastAmpsSegT0(), rollers.lastAmps(), rollers.lastAmpsVel());
                    if (Double.isNaN(rollers.lastAmpsVel()) && Double.isFinite(rollers.lastAmps())) {
                        skewed++;                           // speed / current acquired too far apart
                    }
                    if (rollers.lastAmpsTaper()) {
                        run.noteTaper();                    // the guard tapered: not a free spin-up (refused)
                    }
                }
                first = false;
                if (out == 0) {
                    return null;
                }
                if (screenDue()) {
                    telemetry.addLine(String.format(Locale.US, "measuring %.2f: %.1f s, %d readings", power, t,
                            run.readings()));
                    telemetry.update();
                }
            }
        } finally {
            rollers.stop();
        }
        if (!opModeIsActive()) {
            return null;
        }
        RollerCalibration.Entry e = run.result();
        if (e == null && skewed > 0) {
            abortReason = "speed/current readings too far apart (hub slow)";
        }
        return e;
    }
}
