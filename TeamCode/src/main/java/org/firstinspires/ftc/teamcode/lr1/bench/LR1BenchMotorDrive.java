package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.lr1.hw.GyroYaw;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.DriveRamp;
import org.firstinspires.ftc.teamcode.lr1.logic.HeadingHold;

/**
 * Hand test of every mounted motor with the LR1 config (names in {@link LR1Config}; any motor that is not configured
 * or not plugged in is shown as MISSING and skipped). ONE gamepad (gamepad 1):
 *   Drive (mecanum, max 50 %, hold LB = 25 %): left stick = forward/back + slide left/right, right stick X = turn.
 *     D-pad: forward / back / slide left / slide right at 30 % (to check each direction on its own).
 *   Collector rollers: hold A = IN, hold B = OUT (60 %).
 *   Indexer: hold X = UP the ramp (the kicker runs with it: one button feeds a ball into the flywheel), hold Y = DOWN (80 %).
 *   Turret: left trigger = turn one way, right trigger = the other (max 25 %), only +-90 deg from where it was at INIT
 *     (point the shooter to the BACK before INIT).
 *   Shooter: RB = on / off (60 %, coasts down, auto-off after 60 s). Kicker: runs with X, or hold the RIGHT stick button alone.
 *   Blocker: LEFT stick button toggles BLOCK / RETRACT (closes on BACK / STOP). BACK = stop everything.
 */
@TeleOp(name = "LR1 Motor + Drive Test (all motors)", group = "LR1 Bench")
public class LR1BenchMotorDrive extends LinearOpMode {
    static final double DRIVE_MAX = 0.5, DRIVE_SLOW = 0.25, DPAD = 0.3;
    static final double ROLLERS_P = 0.6, INDEXER_P = 0.8, TURRET_MAX = 0.25, SHOOTER_P = 0.6;
    static final double TURRET_TICKS_PER_DEG = LR1Config.TICKS_435 * 2.75 / 360.0;   // goBILDA turret kit 176T / 64T
    static final double TURRET_LIMIT_DEG = 90.0, SHOOTER_MAX_S = 60.0;

    private DcMotorEx get(String name) {
        try {
            return hardwareMap.get(DcMotorEx.class, name);
        } catch (Exception e) {
            return null;
        }
    }

    private static void set(DcMotorEx m, double p) {
        if (m != null) m.setPower(p);
    }

    @Override
    public void runOpMode() {
        DcMotorEx fl = get(LR1Config.FL), fr = get(LR1Config.FR), bl = get(LR1Config.BL), br = get(LR1Config.BR);
        DcMotorEx rollers = get(LR1Config.ROLLERS), indexer = get(LR1Config.INDEXER);
        DcMotorEx turret = get(LR1Config.TURRET), shooter = get(LR1Config.SHOOTER);
        DcMotorEx[] all = {fl, bl, fr, br, rollers, indexer, turret, shooter};
        String[] names = {"fl", "bl", "fr", "br", "rollers", "indexer", "turret", "shooter"};
        // this bench resets (and drives) the turret encoder without the Turret class: the carried zero is gone
        org.firstinspires.ftc.teamcode.lr1.logic.TurretZeroMemory.invalidate();
        for (DcMotorEx m : all) {
            if (m == null) continue;
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setPower(0);
        }
        if (fr != null) fr.setDirection(DcMotorSimple.Direction.REVERSE);   // as LR1Hardware (3 Dec): fl FWD, fr REV, bl REV, br FWD
        if (bl != null) bl.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotorEx w : new DcMotorEx[]{fl, bl, fr, br}) {               // 4 Dec: hub speed control (as the TeleOps)
            if (w != null) w.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        CRServo kicker;
        Servo blocker;
        try { kicker = hardwareMap.get(CRServo.class, LR1Config.KICKER); } catch (Exception e) { kicker = null; }
        try { blocker = hardwareMap.get(Servo.class, LR1Config.BLOCKER); } catch (Exception e) { blocker = null; }
        if (shooter != null) shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();
        // 5 Dec: Control Hub gyro (hub on its side: robot turn = IMU Y rate, see GyroYaw); all 3 axes are logged
        GyroYaw gyro = GyroYaw.create(hardwareMap);
        IMU imu = gyro == null ? null : gyro.imu();
        HeadingHold hold = new HeadingHold();   // 5 Dec: same start-turn fix as the TeleOps (gyro hold + speed-up ramp)
        DriveRamp ramp = new DriveRamp();

        telemetry.addLine("LR1 Motor + Drive Test - robot ON BLOCKS or room to drive!");
        for (int i = 0; i < all.length; i++) telemetry.addData(names[i], all[i] == null ? "MISSING (not in config)" : "ok");
        telemetry.addLine("Point the shooter to the BACK, then START.");
        telemetry.update();
        waitForStart();
        if (imu != null) imu.resetYaw();
        ElapsedTime runT = new ElapsedTime();

        boolean shooterOn = false, lastRb = false, blockOpen = false, lastLsb = false;
        if (blocker != null) blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS);
        ElapsedTime shooterT = new ElapsedTime();
        double[] amps = new double[all.length];
        int loops = 0;
        // 4 Dec: drive diagnostics for the laptop (adb pull /sdcard/lr1): every loop, wheels fl bl fr br
        org.firstinspires.ftc.teamcode.lr1.hw.CsvLog log = new org.firstinspires.ftc.teamcode.lr1.hw.CsvLog("drivediag",
                "t", "mode", "sy", "sx", "sr", "pFL", "pBL", "pFR", "pBR", "eFL", "eBL", "eFR", "eBR",
                "vFL", "vBL", "vFR", "vBR", "aFL", "aBL", "aFR", "aBR", "volts", "yaw", "pitch", "roll", "wx", "wy", "wz", "gyroDeg", "holdR");
        ElapsedTime logT = new ElapsedTime();
        try {
            while (opModeIsActive()) {
                // ---- drive
                double y = -gamepad1.left_stick_y, x = gamepad1.left_stick_x, r = gamepad1.right_stick_x;
                double max = gamepad1.left_bumper ? DRIVE_SLOW : DRIVE_MAX;
                String driveMode = "sticks";
                if (gamepad1.dpad_up) { y = 1; x = 0; r = 0; max = DPAD; driveMode = "FORWARD"; }
                else if (gamepad1.dpad_down) { y = -1; x = 0; r = 0; max = DPAD; driveMode = "BACK"; }
                else if (gamepad1.dpad_left) { y = 0; x = -1; r = 0; max = DPAD; driveMode = "SLIDE LEFT"; }
                else if (gamepad1.dpad_right) { y = 0; x = 1; r = 0; max = DPAD; driveMode = "SLIDE RIGHT"; }
                double now = runT.seconds();
                double gyroRad = gyro == null ? Double.NaN : gyro.update();
                r = hold.update(now, gyroRad, r, Math.abs(x) > 0.05 || Math.abs(y) > 0.05, 0.05);
                double holdR = r;
                double pfl = y + x + r, pbl = y - x + r, pfr = y - x - r, pbr = y + x - r;
                double n = Math.max(1.0, Math.max(Math.max(Math.abs(pfl), Math.abs(pbl)), Math.max(Math.abs(pfr), Math.abs(pbr))));
                double[] wp = ramp.apply(now, new double[]{pfl / n * max, pbl / n * max, pfr / n * max, pbr / n * max});
                set(fl, wp[0]);
                set(bl, wp[1]);
                set(fr, wp[2]);
                set(br, wp[3]);

                // ---- collector, indexer
                set(rollers, gamepad1.a ? ROLLERS_P : gamepad1.b ? -ROLLERS_P : 0);
                set(indexer, gamepad1.x ? INDEXER_P : gamepad1.y ? -INDEXER_P : 0);

                // ---- turret (+-90 deg soft window from INIT)
                double tp = (gamepad1.right_trigger - gamepad1.left_trigger) * TURRET_MAX;
                double tdeg = turret == null ? 0 : turret.getCurrentPosition() / TURRET_TICKS_PER_DEG;
                if ((tdeg >= TURRET_LIMIT_DEG && tp > 0) || (tdeg <= -TURRET_LIMIT_DEG && tp < 0)) tp = 0;
                set(turret, tp);

                // ---- shooter
                if (gamepad1.right_bumper && !lastRb) {
                    shooterOn = !shooterOn;
                    shooterT.reset();
                }
                lastRb = gamepad1.right_bumper;
                if (shooterOn && shooterT.seconds() > SHOOTER_MAX_S) shooterOn = false;
                if (gamepad1.back) {
                    shooterOn = false;
                    for (DcMotorEx m : all) set(m, 0);
                }
                set(shooter, shooterOn ? SHOOTER_P : 0);

                // ---- kicker (hold right stick button) + blocker (left stick button toggles BLOCK / RETRACT)
                boolean kick = (gamepad1.right_stick_button || gamepad1.x) && !gamepad1.back;   // 3 Dec: kicker runs with indexer UP
                if (kicker != null) kicker.setPower(kick ? 1.0 : 0.0);
                if (gamepad1.left_stick_button && !lastLsb) blockOpen = !blockOpen;
                lastLsb = gamepad1.left_stick_button;
                if (gamepad1.back) blockOpen = false;
                if (blocker != null) blocker.setPosition(blockOpen ? LR1Config.BLOCKER_RETRACT_POS : LR1Config.BLOCKER_BLOCK_POS);

                // ---- telemetry (motor current read every 5th loop: each read is a hub round trip)
                if (loops++ % 5 == 0) {
                    for (int i = 0; i < all.length; i++) amps[i] = all[i] == null ? 0 : all[i].getCurrent(CurrentUnit.AMPS);
                }
                DcMotorEx[] w = {fl, bl, fr, br};
                Object[] row = new Object[30];
                row[0] = logT.seconds();
                row[1] = driveMode;
                row[2] = y;
                row[3] = x;
                row[4] = r;
                for (int i = 0; i < 4; i++) {
                    row[5 + i] = w[i] == null ? 0 : w[i].getPower();
                    row[9 + i] = w[i] == null ? 0 : w[i].getCurrentPosition();
                    row[13 + i] = w[i] == null ? 0 : w[i].getVelocity();
                    row[17 + i] = amps[i];                        // all[] order starts fl, bl, fr, br
                }
                row[21] = battery.getVoltage();
                double yawDeg = Double.NaN;
                if (imu != null) {
                    YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();
                    AngularVelocity av = imu.getRobotAngularVelocity(AngleUnit.DEGREES);
                    yawDeg = a.getYaw(AngleUnit.DEGREES);
                    row[22] = yawDeg;
                    row[23] = a.getPitch(AngleUnit.DEGREES);
                    row[24] = a.getRoll(AngleUnit.DEGREES);
                    row[25] = av.xRotationRate;
                    row[26] = av.yRotationRate;
                    row[27] = av.zRotationRate;
                } else {
                    for (int i = 22; i < 28; i++) row[i] = "";
                }
                row[28] = Math.toDegrees(gyroRad);
                row[29] = holdR;
                telemetry.addData("Gyro heading", gyro == null ? "MISSING" : String.format(java.util.Locale.US, "%.1f deg (CCW +)  hold: %s", Math.toDegrees(gyroRad), hold.status()));
                log.row(row);
                telemetry.addData("Drive", "%s  (max %.2f)", driveMode, max);
                telemetry.addData("Turret", "%.0f deg from INIT (limit +-%.0f)", tdeg, TURRET_LIMIT_DEG);
                telemetry.addData("Shooter", shooterOn ? "ON %.0f s" : "off", shooterT.seconds());
                for (int i = 0; i < all.length; i++) {
                    DcMotorEx m = all[i];
                    if (m == null) {
                        telemetry.addData(names[i], "MISSING");
                    } else {
                        telemetry.addData(names[i], "pwr %+.2f  enc %6d  %5.0f t/s  %.1f A", m.getPower(), m.getCurrentPosition(),
                                m.getVelocity(), amps[i]);
                    }
                }
                telemetry.addData("Kicker", kicker == null ? "MISSING" : (gamepad1.right_stick_button || gamepad1.x ? "RUNNING" : "off"));
                telemetry.addData("Blocker", blocker == null ? "MISSING" : (blockOpen ? "RETRACT (open)" : "BLOCK (closed)"));
                telemetry.addData("Battery", "%.2f V", battery.getVoltage());
                telemetry.addData("Log", log.status());
                telemetry.addLine("Drive | A/B rollers | X indexer UP + kicker, Y indexer DOWN | LT/RT turret | RB shooter | R-stick btn kicker only | L-stick btn blocker | BACK stop");
                telemetry.update();
            }
        } finally {
            log.close();
            for (DcMotorEx m : all) set(m, 0);
            if (kicker != null) kicker.setPower(0);
            if (blocker != null) blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS);
        }
    }
}
