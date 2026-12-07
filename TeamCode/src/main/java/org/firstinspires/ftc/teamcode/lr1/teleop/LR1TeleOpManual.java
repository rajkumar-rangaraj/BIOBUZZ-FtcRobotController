package org.firstinspires.ftc.teamcode.lr1.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.logic.ManualFeed;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretZeroMemory;
import org.firstinspires.ftc.teamcode.lr1.subsystems.ProtectedMotor;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Shooter;

/**
 * BACKUP TeleOp (4 Dec, team): everything by hand, NO pre-checks - INIT, PLAY, drive. Use it for testing and in a
 * match when the main TeleOp cannot be used (turret not zeroed, Pinpoint / camera / pose problem). The main
 * TeleOp (LR1TeleOpBase) is unchanged.
 * <p>
 * 6 Dec: the SAME buttons as the Driver Manual (LR1 TeleOp RED / BLUE) wherever MANUAL has the same job.
 * Gamepad 1: left stick + right stick X = drive (robot-centric), hold L3 = slow; hold RT = intake IN, hold LT = intake
 * OUT; hold RB = indexer IN (flywheel ON: SHOOT = back-off, blocker opens, indexer + kicker while at speed; release =
 * stop, blocker closes), hold LB = indexer OUT; X = flywheel ON, B = flywheel OFF + turret stop; A = scoop out / in;
 * tap Y = clear faults. MANUAL only: D-pad up / down = flywheel speed preset, hold D-pad right / left = turret right /
 * left. Every loop's buttons + outputs go to /sdcard/lr1/manual_*.csv.
 * <p>
 * Kept protections only: turret within +-{@value #TURRET_RANGE_DEG} deg of where it was at INIT (the cable loop) and a
 * turret current cut-off; indexer / roller stall guards; the shooter guard; the blocker never closes on a moving feed.
 */
@TeleOp(name = "LR1 TeleOp MANUAL (backup)", group = "LR1")
public class LR1TeleOpManual extends LinearOpMode {
    static final double[] RPM_PRESETS = {2600, 2750, 2880};
    static final String[] PRESET_NAMES = {"NEAR", "MID", "FAR"};
    static final double COLLECT_POWER = 0.8, EJECT_POWER = 0.6, PACK_POWER = 0.4, UNJAM_POWER = 0.4;
    static final double TURRET_POWER = 0.25, TURRET_RANGE_DEG = 120.0, TURRET_TRIP_S = 0.25;
    static final double FLYWHEEL_OK_FRACTION = 0.95;
    /** SCOOP_GROUND_FIX: PWM stays on for the measured swing + margin (start 1.0 s), then off */
    static final double SCOOP_PWM_S = 1.0;

    @Override
    public void runOpMode() {
        LR1Hardware hw = new LR1Hardware(hardwareMap);
        try {
            run(hw);
        } finally {
            hw.stopAll();
        }
    }

    private static int b(boolean v) {
        return v ? 1 : 0;
    }

    private void run(LR1Hardware hw) {
        hw.driveSpeedControl();                                // 4 Dec: equal wheel speeds (robot curved right)
        TeleOpConfig cfg = new TeleOpConfig();
        Shooter shooter = new Shooter(hw.shooter);
        ProtectedMotor indexer = new ProtectedMotor(LR1Config.INDEXER, hw.indexer);
        indexer.guard.stallPower = LR1Config.INDEXER_STALL_POWER;
        ProtectedMotor rollers = new ProtectedMotor(LR1Config.ROLLERS, hw.rollers);
        ManualFeed feed = new ManualFeed();
        DcMotorEx[] wheels = {hw.fl, hw.fr, hw.bl, hw.br};
        if (hw.blocker != null) {
            hw.blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS);
        }
        telemetry.setMsTransmissionInterval(100);

        while (opModeInInit()) {
            telemetry.addLine("LR1 TeleOp MANUAL (backup) - no checks, everything by hand");
            telemetry.addLine("Point the SHOOTER TO THE BACK now: the turret may turn +-" + (int) TURRET_RANGE_DEG
                    + " deg from here");
            telemetry.addLine("Same buttons as the Driver Manual: RT intake IN, LT OUT | RB indexer IN / SHOOT, LB OUT");
            telemetry.addLine("X flywheel ON, B OFF | A scoop | tap Y clear faults | L3 slow");
            telemetry.addLine("MANUAL only: D-pad up/down = speed, hold D-pad right/left = turret");
            telemetry.addData("Not configured", hw.missingText());
            telemetry.addData("Battery", "%.2f V", hw.volts());
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }

        hw.refresh();
        double turretInit = hw.turret == null ? 0 : hw.turret.getCurrentPosition();
        double ticksPerDeg = LR1Config.TICKS_435 * 2.75 / 360.0;          // goBILDA turret kit 176T / 64T
        ElapsedTime clock = new ElapsedTime();
        boolean flywheelOn = false, lastA = false, lastUp = false, lastDown = false, lastY = false;
        boolean scoopOut = false;
        double scoopT = -10;
        CsvLog log = new CsvLog("manual", "t", "lx", "ly", "rx", "LT", "RT", "LB", "RB", "A", "B", "X", "Y",
                "dUp", "dDown", "dLeft", "dRight", "L3", "R3", "start", "back", "flywheel", "rpm", "targetRpm",
                "feed", "indexer", "rollers", "turret", "scoop", "faults");
        int preset = 0;
        double turretHighSince = Double.NaN, volts = hw.volts();
        boolean turretTripped = false;
        int loop = 0;

        while (opModeIsActive()) {
            hw.refresh();
            double t = clock.seconds();
            if (loop++ % 10 == 0) {
                volts = hw.volts();
            }

            // ---------- drive (robot-centric, no pose needed) ----------
            double[] d = DriveMath.drive(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x, false,
                    Double.NaN, 0, gamepad1.left_stick_button, cfg);
            for (int i = 0; i < 4; i++) {
                LR1Hardware.power(wheels[i], d[i]);
            }

            // ---------- flywheel ----------
            if (gamepad1.x) {
                flywheelOn = true;
            }
            if (gamepad1.b) {
                flywheelOn = false;
            }
            if (gamepad1.dpad_up && !lastUp) {
                preset = Math.min(RPM_PRESETS.length - 1, preset + 1);
            }
            if (gamepad1.dpad_down && !lastDown) {
                preset = Math.max(0, preset - 1);
            }
            if (gamepad1.y && !lastY) {
                shooter.resetFault();
                indexer.guard.reset();
                rollers.guard.reset();
                turretTripped = false;
            }
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastY = gamepad1.y;
            double target = flywheelOn ? RPM_PRESETS[preset] : 0;
            shooter.setTargetRpm(target);
            shooter.update(t, volts);
            boolean flywheelOk = flywheelOn && !shooter.faulted() && shooter.rpm() >= FLYWHEEL_OK_FRACTION * target;

            // ---------- feed / shoot (kicker + indexer FIRST, blocker LAST) ----------
            // RB: flywheel ON = shoot; flywheel OFF = indexer IN only (store, blocker stays closed)
            feed.update(t, flywheelOn && gamepad1.right_bumper, flywheelOk);
            double idx = feed.indexer;
            if (feed.state() == ManualFeed.State.IDLE) {
                if (gamepad1.right_bumper && !flywheelOn) {
                    idx = PACK_POWER;
                } else if (gamepad1.left_bumper) {
                    idx = -UNJAM_POWER;
                }
            }
            if (hw.kicker != null) {
                hw.kicker.setPower(feed.kicker);
            }
            indexer.set(t, idx, idx != 0);

            // ---------- collector ----------
            double roll = gamepad1.right_trigger > 0.5 ? COLLECT_POWER : gamepad1.left_trigger > 0.5 ? -EJECT_POWER : 0;
            rollers.set(t, roll, roll != 0);
            if (hw.blocker != null) {
                hw.blocker.setPosition(feed.blockerRetract ? LR1Config.BLOCKER_RETRACT_POS : LR1Config.BLOCKER_BLOCK_POS);
            }

            // ---------- scoop: A = out / in; PWM off after the swing (the stops hold it) ----------
            if (gamepad1.a && !lastA && hw.scoop != null) {
                scoopOut = !scoopOut;
                hw.servoTo(hw.scoop, scoopOut ? LR1Config.SCOOP_DEPLOY_POS : LR1Config.SCOOP_STOW_POS);
                scoopT = t;
            }
            lastA = gamepad1.a;
            if (hw.scoop != null && t - scoopT > SCOOP_PWM_S && t - scoopT < SCOOP_PWM_S + 0.2) {
                hw.servoOff(hw.scoop);
            }

            // ---------- turret (by hand, +-120 deg from INIT, current cut-off) ----------
            double rel = hw.turret == null ? 0 : (hw.turret.getCurrentPosition() - turretInit) / ticksPerDeg;
            double tp = gamepad1.dpad_right ? TURRET_POWER : gamepad1.dpad_left ? -TURRET_POWER : 0;
            if ((rel >= TURRET_RANGE_DEG && tp > 0) || (rel <= -TURRET_RANGE_DEG && tp < 0)) {
                tp = 0;
            }
            double tAmps = tp != 0 ? LR1Hardware.amps(hw.turret) : Double.NaN;
            if (!Double.isNaN(tAmps) && tAmps > LR1Config.TURRET_LIMIT_AMPS) {
                if (Double.isNaN(turretHighSince)) {
                    turretHighSince = t;
                } else if (t - turretHighSince >= TURRET_TRIP_S) {
                    turretTripped = true;
                }
            } else {
                turretHighSince = Double.NaN;
            }
            if (turretTripped || gamepad1.b) {
                tp = 0;
            }
            if (tp != 0) {
                TurretZeroMemory.invalidate();              // moved outside the Turret class: the main TeleOp must re-zero
            }
            LR1Hardware.power(hw.turret, tp);

            log.row(t, gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x, gamepad1.left_trigger,
                    gamepad1.right_trigger, b(gamepad1.left_bumper), b(gamepad1.right_bumper), b(gamepad1.a),
                    b(gamepad1.b), b(gamepad1.x), b(gamepad1.y), b(gamepad1.dpad_up), b(gamepad1.dpad_down),
                    b(gamepad1.dpad_left), b(gamepad1.dpad_right), b(gamepad1.left_stick_button),
                    b(gamepad1.right_stick_button), b(gamepad1.start), b(gamepad1.back), b(flywheelOn), shooter.rpm(),
                    target, feed.state(), idx, roll, tp, scoopOut ? "OUT" : "IN",
                    (shooter.faulted() ? "shooter " : "") + (indexer.jammed() ? "indexer " : "")
                            + (rollers.jammed() ? "rollers " : "") + (turretTripped ? "turret" : ""));

            // ---------- screen ----------
            if (loop % 4 == 0) {
                telemetry.addLine("MANUAL (backup) - no auto-aim, aim by hand");
                telemetry.addData("Flywheel", "%s  %s %.0f RPM  now %.0f  %s", flywheelOn ? "ON" : "off",
                        PRESET_NAMES[preset], RPM_PRESETS[preset], shooter.rpm(),
                        shooter.faulted() ? "FAULT: " + shooter.faultReason() : flywheelOk ? "READY" : "");
                telemetry.addData("Feed", "%s%s", feed.state(), feed.state() == ManualFeed.State.FEED && !flywheelOk
                        ? " (waiting for the flywheel - X on?)" : "");
                telemetry.addData("Turret", "%+.0f deg from INIT (limit +-%.0f)%s", rel, TURRET_RANGE_DEG,
                        turretTripped ? "  CURRENT TRIP - tap Y clears" : "");
                telemetry.addData("Indexer / rollers", "%s / %s", indexer.jammed() ? "JAM (tap Y clears)" : "ok",
                        rollers.jammed() ? "JAM (tap Y clears)" : "ok");
                telemetry.addData("Scoop (A)", scoopOut ? "OUT" : "IN");
                telemetry.addData("Battery", "%.1f V", volts);
                telemetry.update();
            }
        }
        log.close();
    }
}
