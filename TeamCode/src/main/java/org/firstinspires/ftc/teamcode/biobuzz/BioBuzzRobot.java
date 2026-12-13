package org.firstinspires.ftc.teamcode.biobuzz;

import static org.firstinspires.ftc.teamcode.biobuzz.BioBuzzConstants.*;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * All BIOBUZZ hardware and the low-level commands shared by TeleOp, Autonomous and Calibration.
 * The constructor only configures hardware; it never moves a motor or servo.
 */
public class BioBuzzRobot {
    public final DcMotorEx leftFront;
    public final DcMotorEx rightFront;
    public final DcMotorEx leftBack;
    public final DcMotorEx rightBack;
    public final DcMotorEx intake;
    public final DcMotorEx launcher;
    public final DcMotorEx indexer;
    public final CRServo leftIntakeServo;
    public final CRServo rightIntakeServo;
    public final Servo flowerArm;
    public final IMU imu;
    public final VoltageSensor battery;

    private boolean launcherOn = false;
    /** Last commanded outputs, kept for diagnostics (reading them back from the hub would cost loop time). */
    public final double[] lastDrivePower = new double[4];
    public double lastIntakePower = 0;
    public double lastIndexerPower = 0;
    /** Launcher current from the last launcherCurrentAmps() this loop (NaN = not read; TeleOp reads it only while firing). */
    public double lastLauncherAmps = Double.NaN;
    /** TeleOp field-centric driving, for the diagnostics log: heading relative to the drivers, and whether it was used. */
    public double lastDriveHeadingDeg = Double.NaN;
    public boolean lastFieldDrive = false;
    private double launcherTarget = 0;
    private final ElapsedTime launcherTimer = new ElapsedTime();
    private final LauncherGate launcherGate = LauncherGate.standard();
    private final ElapsedTime clock = new ElapsedTime();
    private boolean readyCached = false;
    private double readyAt = -1;
    /** launcherReady() reuses its last answer for this long: one decision per loop, the same one logs and checks see. */
    static final double READY_CACHE_SEC = 0.03;

    public enum ArmState { UNKNOWN, STOWED, DEPLOYED }
    private ArmState armState = ArmState.UNKNOWN;

    public BioBuzzRobot(HardwareMap hw) {
        for (LynxModule hub : hw.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        leftFront = hw.get(DcMotorEx.class, LEFT_FRONT_DRIVE);
        rightFront = hw.get(DcMotorEx.class, RIGHT_FRONT_DRIVE);
        leftBack = hw.get(DcMotorEx.class, LEFT_BACK_DRIVE);
        rightBack = hw.get(DcMotorEx.class, RIGHT_BACK_DRIVE);
        intake = hw.get(DcMotorEx.class, INTAKE);
        launcher = hw.get(DcMotorEx.class, LAUNCHER);
        indexer = hw.get(DcMotorEx.class, INDEXER);
        leftIntakeServo = hw.get(CRServo.class, LEFT_INTAKE_SERVO);
        rightIntakeServo = hw.get(CRServo.class, RIGHT_INTAKE_SERVO);
        flowerArm = hw.get(Servo.class, FLOWER_ARM);
        imu = hw.get(IMU.class, IMU_NAME);
        battery = hw.voltageSensor.iterator().next();

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotorEx m : driveMotors()) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        resetDriveEncoders();

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        indexer.setDirection(INDEXER_DIRECTION);
        indexer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        indexer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        indexer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        if (flowerArm instanceof ServoImplEx) {
            ((ServoImplEx) flowerArm).setPwmRange(new PwmControl.PwmRange(ARM_PWM_MIN_US, ARM_PWM_MAX_US));
        }

        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
        ArmCalibration.reload();
    }

    public DcMotorEx[] driveMotors() {
        return new DcMotorEx[]{leftFront, rightFront, leftBack, rightBack};
    }

    // ---------------- Drive ----------------

    /** forward + = intake side, strafeRight + = robot right, turnCw + = clockwise (seen from above). */
    public void drive(double forward, double strafeRight, double turnCw, double scale) {
        double[] p = MecanumMath.wheelPowers(forward, strafeRight, turnCw, scale);
        System.arraycopy(p, 0, lastDrivePower, 0, 4);
        leftFront.setPower(p[MecanumMath.LF]);
        rightFront.setPower(p[MecanumMath.RF]);
        leftBack.setPower(p[MecanumMath.LB]);
        rightBack.setPower(p[MecanumMath.RB]);
    }

    /** TeleOp driving: translation first, turn on top (DRIVE_TRANSLATION_FIRST; false = {@link #drive}). */
    public void driveTeleOp(double forward, double strafeRight, double turnCw, double scale) {
        if (!BioBuzzConstants.DRIVE_TRANSLATION_FIRST) {
            drive(forward, strafeRight, turnCw, scale);
            return;
        }
        double[] p = MecanumMath.wheelPowersTranslationFirst(forward, strafeRight, turnCw, scale,
                BioBuzzConstants.DRIVE_MIN_TURN_FRACTION);
        System.arraycopy(p, 0, lastDrivePower, 0, 4);
        leftFront.setPower(p[MecanumMath.LF]);
        rightFront.setPower(p[MecanumMath.RF]);
        leftBack.setPower(p[MecanumMath.LB]);
        rightBack.setPower(p[MecanumMath.RB]);
    }

    public void stopDrive() {
        drive(0, 0, 0, 0);
    }

    public void resetDriveEncoders() {
        for (DcMotorEx m : driveMotors()) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    public double[] driveTicks() {
        return new double[]{leftFront.getCurrentPosition(), rightFront.getCurrentPosition(),
                leftBack.getCurrentPosition(), rightBack.getCurrentPosition()};
    }

    public double forwardInches() {
        return MecanumMath.forward(driveTicks()) / DRIVE_TICKS_PER_INCH;
    }

    public double strafeRightInches() {
        return MecanumMath.strafeRight(driveTicks()) / DRIVE_TICKS_PER_INCH / STRAFE_MULTIPLIER;
    }

    /** Counter-clockwise positive, degrees. */
    public double headingDeg() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    // ---------------- Intake ----------------

    public void setIntake(double power) {
        power = Range.clip(power, -1, 1);
        lastIntakePower = power;
        intake.setPower(power);
        leftIntakeServo.setPower(power);
        rightIntakeServo.setPower(power);
    }

    // ---------------- Launcher ----------------

    /** velocity <= 0 lets the flywheel coast down. */
    public void setLauncherVelocity(double ticksPerSecond) {
        if (ticksPerSecond <= 0) {
            if (launcherOn) {
                launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                launcher.setPower(0);
            }
            launcherOn = false;
            launcherTarget = 0;
            launcherGate.reset();
            readyCached = false;
            readyAt = -1;
            return;
        }
        if (!launcherOn) {
            launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, LAUNCHER_PIDF);
            launcherTimer.reset();
            launcherOn = true;
        }
        double newTarget = Range.clip(ticksPerSecond, 0, LAUNCHER_MAX_VELOCITY);
        if (newTarget != launcherTarget) {
            readyAt = -1;                                       // a new target must qualify on its own
        }
        launcherTarget = newTarget;
        launcher.setVelocity(launcherTarget);
    }

    public boolean isLauncherOn() {
        return launcherOn;
    }

    public double launcherTarget() {
        return launcherTarget;
    }

    public double launcherVelocity() {
        return launcher.getVelocity();
    }

    /** Launcher motor current (A). Not in the hub's bulk read: each call costs a hub transaction (~2-3 ms). */
    public double launcherCurrentAmps() {
        lastLauncherAmps = launcher.getCurrent(CurrentUnit.AMPS);
        return lastLauncherAmps;
    }

    /**
     * Ready to fire the next ball: speed within LAUNCHER_READY_TOLERANCE of the target for LAUNCHER_READY_HOLD_SEC
     * (see {@link LauncherGate}). Op modes decide once per loop with {@link #updateLauncherReady()} (right after setting
     * the speed); this returns that answer for READY_CACHE_SEC, so logs and checks in the same loop see the same one.
     * A new target speed always forces a fresh decision.
     */
    public boolean launcherReady() {
        if (readyAt >= 0 && clock.seconds() - readyAt < READY_CACHE_SEC) {
            return readyCached;
        }
        return updateLauncherReady();
    }

    /** Re-decides now (with a fresh speed reading); launcherReady() calls this when its last answer is too old. */
    public boolean updateLauncherReady() {
        readyAt = clock.seconds();
        if (!launcherOn) {
            launcherGate.reset();
            readyCached = false;
        } else {
            readyCached = launcherGate.update(readyAt, launcherTarget, launcherVelocity());
        }
        return readyCached;
    }

    /** True when the last {@link #launcherReady()} was only allowed by the 1 s fallback (speed not settled). */
    public boolean launcherReadyByFallback() {
        return launcherOn && launcherGate.usedFallback();
    }

    /** Non-null when the launcher has had time to spin up but its encoder reading makes no sense. */
    public String launcherWarning() {
        if (!launcherOn || launcherTimer.seconds() < LAUNCHER_ENCODER_WARNING_SEC) {
            return null;
        }
        double v = launcherVelocity();
        if (v < -50) {
            return "Launcher velocity negative: check motor/encoder polarity";
        }
        if (Math.abs(v) < 50) {
            return "Launcher reads ~0: check launcher encoder cable";
        }
        return null;
    }

    // ---------------- Indexer ----------------

    public void setIndexerPower(double power) {
        lastIndexerPower = Range.clip(power, -1, 1);
        indexer.setPower(lastIndexerPower);
    }

    public int indexerTicks() {
        return indexer.getCurrentPosition();
    }

    // ---------------- Flower arm ----------------

    public static boolean armCalibrated() {
        return ArmCalibration.valid(ArmCalibration.deployPosition(), ArmCalibration.stowDirection());
    }

    public static double armStowPosition() {
        return ArmCalibration.stowPosition(ArmCalibration.deployPosition(), ArmCalibration.stowDirection());
    }

    public boolean deployArm() {
        if (!armCalibrated()) {
            return false;
        }
        flowerArm.setPosition(ArmCalibration.deployPosition());
        armState = ArmState.DEPLOYED;
        return true;
    }

    public boolean stowArm() {
        if (!armCalibrated()) {
            return false;
        }
        flowerArm.setPosition(armStowPosition());
        armState = ArmState.STOWED;
        return true;
    }

    public ArmState armState() {
        return armState;
    }

    public void stopMechanisms() {
        setIntake(0);
        setIndexerPower(0);
        setLauncherVelocity(0);
    }

    public void stopAll() {
        stopDrive();
        stopMechanisms();
    }
}
