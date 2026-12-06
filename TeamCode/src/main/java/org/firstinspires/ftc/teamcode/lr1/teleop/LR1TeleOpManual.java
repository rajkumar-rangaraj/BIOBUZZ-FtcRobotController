package org.firstinspires.ftc.teamcode.lr1.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.logic.DriveRamp;
import org.firstinspires.ftc.teamcode.lr1.logic.HeadingHold;
import org.firstinspires.ftc.teamcode.lr1.logic.ManualFeed;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretZeroMemory;
import org.firstinspires.ftc.teamcode.lr1.subsystems.ProtectedMotor;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Shooter;

/**
 * BACKUP TeleOp (4 Dec, team): everything by hand, NO pre-checks - INIT, PLAY, drive. Use it for testing and in a
 * match when the main TeleOp cannot be used (turret not zeroed, Pinpoint / camera / pose problem). The main
 * TeleOp (LR1TeleOpBase) is unchanged.
 * <p>
 * Gamepad 1: left stick + right stick X = drive (robot-centric), hold RB = slow; hold LT = collect, hold LB = eject;
 * A = flywheel on / off, D-pad up / down = speed preset; hold RT = FEED (back-off, blocker opens, indexer + kicker
 * while the flywheel is at speed; release = stop, blocker closes); right / left stick button (hold) = turret right /
 * left; hold Y = indexer pack, hold X = indexer reverse; B = clear motor faults; BACK = stop everything.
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

    @Override
    public void runOpMode() {
        LR1Hardware hw = new LR1Hardware(hardwareMap);
        try {
            run(hw);
        } finally {
            hw.stopAll();
        }
    }

    private void run(LR1Hardware hw) {
        hw.driveSpeedControl();                                // 4 Dec: equal wheel speeds (robot curved right)
        TeleOpConfig cfg = new TeleOpConfig();
        Shooter shooter = new Shooter(hw.shooter);
        ProtectedMotor indexer = new ProtectedMotor(LR1Config.INDEXER, hw.indexer);
        indexer.guard.stallPower = LR1Config.INDEXER_STALL_POWER;
        ProtectedMotor rollers = new ProtectedMotor(LR1Config.ROLLERS, hw.rollers);
        ManualFeed feed = new ManualFeed();
        HeadingHold hold = new HeadingHold();                // 5 Dec: the robot turned at every start (Control Hub gyro)
        DriveRamp ramp = new DriveRamp();                    // 5 Dec: the right wheels lag while speeding up
        hold.enabled = cfg.headingHold;
        boolean lastLeft = false;
        DcMotorEx[] wheels = {hw.fl, hw.fr, hw.bl, hw.br};
        if (hw.blocker != null) {
            hw.blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS);
        }
        telemetry.setMsTransmissionInterval(100);

        while (opModeInInit()) {
            telemetry.addLine("LR1 TeleOp MANUAL (backup) - no checks, everything by hand");
            telemetry.addLine("Point the SHOOTER TO THE BACK now: the turret may turn +-" + (int) TURRET_RANGE_DEG
                    + " deg from here");
            telemetry.addLine("Drive: sticks (RB slow) | LT collect, LB eject | A flywheel, D-pad up/down speed");
            telemetry.addLine("RT hold = SHOOT | R3 / L3 hold = turret right / left | Y pack, X unjam | B clear | BACK stop");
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
        boolean flywheelOn = false, lastA = false, lastUp = false, lastDown = false, lastB = false;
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

            // ---------- BACK = stop everything ----------
            if (gamepad1.back) {
                flywheelOn = false;
                feed.abort(t);
                shooter.setTargetRpm(0);
                shooter.update(t, volts);
                indexer.set(t, 0, false);
                rollers.set(t, 0, false);
                LR1Hardware.power(hw.turret, 0);
                for (DcMotorEx w : wheels) {
                    LR1Hardware.power(w, 0);
                }
                if (hw.kicker != null) {
                    hw.kicker.setPower(0);
                }
                if (hw.blocker != null) {
                    hw.blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS);
                }
                telemetry.addLine("STOPPED (BACK) - release BACK to continue");
                telemetry.update();
                continue;
            }

            // ---------- drive (robot-centric, no pose needed; D-pad LEFT = heading hold on / off) ----------
            if (gamepad1.dpad_left && !lastLeft) {
                hold.enabled = !hold.enabled;
                hold.reset();
            }
            lastLeft = gamepad1.dpad_left;
            double rx = hold.update(t, hw.gyroHeadingRad(), gamepad1.right_stick_x,
                    Math.abs(gamepad1.left_stick_x) > cfg.stickDeadband || Math.abs(gamepad1.left_stick_y) > cfg.stickDeadband,
                    cfg.stickDeadband);
            double[] d = ramp.apply(t, DriveMath.drive(gamepad1.left_stick_x, gamepad1.left_stick_y, rx, false,
                    Double.NaN, 0, gamepad1.right_bumper, cfg));
            for (int i = 0; i < 4; i++) {
                LR1Hardware.power(wheels[i], d[i]);
            }

            // ---------- flywheel ----------
            if (gamepad1.a && !lastA) {
                flywheelOn = !flywheelOn;
            }
            if (gamepad1.dpad_up && !lastUp) {
                preset = Math.min(RPM_PRESETS.length - 1, preset + 1);
            }
            if (gamepad1.dpad_down && !lastDown) {
                preset = Math.max(0, preset - 1);
            }
            if (gamepad1.b && !lastB) {
                shooter.resetFault();
                indexer.guard.reset();
                rollers.guard.reset();
                turretTripped = false;
            }
            lastA = gamepad1.a;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastB = gamepad1.b;
            double target = flywheelOn ? RPM_PRESETS[preset] : 0;
            shooter.setTargetRpm(target);
            shooter.update(t, volts);
            boolean flywheelOk = flywheelOn && !shooter.faulted() && shooter.rpm() >= FLYWHEEL_OK_FRACTION * target;

            // ---------- feed / shoot (kicker + indexer FIRST, blocker LAST) ----------
            feed.update(t, gamepad1.right_trigger > 0.5, flywheelOk);
            double idx = feed.indexer;
            if (feed.state() == ManualFeed.State.IDLE) {
                if (gamepad1.y) {
                    idx = PACK_POWER;
                } else if (gamepad1.x) {
                    idx = -UNJAM_POWER;
                }
            }
            if (hw.kicker != null) {
                hw.kicker.setPower(feed.kicker);
            }
            indexer.set(t, idx, idx != 0);

            // ---------- collector ----------
            double roll = gamepad1.left_trigger > 0.5 ? COLLECT_POWER : gamepad1.left_bumper ? -EJECT_POWER : 0;
            rollers.set(t, roll, roll != 0);
            if (hw.blocker != null) {
                hw.blocker.setPosition(feed.blockerRetract ? LR1Config.BLOCKER_RETRACT_POS : LR1Config.BLOCKER_BLOCK_POS);
            }

            // ---------- turret (by hand, +-120 deg from INIT, current cut-off) ----------
            double rel = hw.turret == null ? 0 : (hw.turret.getCurrentPosition() - turretInit) / ticksPerDeg;
            double tp = gamepad1.right_stick_button ? TURRET_POWER : gamepad1.left_stick_button ? -TURRET_POWER : 0;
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
            if (turretTripped) {
                tp = 0;
            }
            if (tp != 0) {
                TurretZeroMemory.invalidate();              // moved outside the Turret class: the main TeleOp must re-zero
            }
            LR1Hardware.power(hw.turret, tp);

            // ---------- screen ----------
            if (loop % 4 == 0) {
                telemetry.addLine("MANUAL (backup) - no auto-aim, aim by hand");
                telemetry.addData("Flywheel", "%s  %s %.0f RPM  now %.0f  %s", flywheelOn ? "ON" : "off",
                        PRESET_NAMES[preset], RPM_PRESETS[preset], shooter.rpm(),
                        shooter.faulted() ? "FAULT: " + shooter.faultReason() : flywheelOk ? "READY" : "");
                telemetry.addData("Feed", "%s%s", feed.state(), feed.state() == ManualFeed.State.FEED && !flywheelOk
                        ? " (waiting for the flywheel - A on?)" : "");
                telemetry.addData("Turret", "%+.0f deg from INIT (limit +-%.0f)%s", rel, TURRET_RANGE_DEG,
                        turretTripped ? "  CURRENT TRIP - B clears" : "");
                telemetry.addData("Indexer / rollers", "%s / %s", indexer.jammed() ? "JAM (B clears)" : "ok",
                        rollers.jammed() ? "JAM (B clears)" : "ok");
                telemetry.addData("Heading hold", "%s  (D-pad LEFT toggles)", hold.status());
                telemetry.addData("Battery", "%.1f V", volts);
                telemetry.update();
            }
        }
    }
}
