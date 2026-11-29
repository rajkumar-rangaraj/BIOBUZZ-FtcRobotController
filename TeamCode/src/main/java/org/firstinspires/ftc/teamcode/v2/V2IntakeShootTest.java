package org.firstinspires.ftc.teamcode.v2;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * v2 Intake-Queue-Shoot Test: the ball-through test with only 4 motors connected (intake, queue, 2 flywheel motors).
 * Nothing else needs to be in the configuration. Robot on a box, a net or a wall in front of the flywheel.
 *
 * The flywheel runs on SPEED control: the hub holds the set speed on both motors (same target, launcher2 the opposite
 * sign because it faces launcher in the CAD), so the speed no longer sags with the battery or after each ball.
 *
 * Controls (gamepad 1):
 *   A        flywheel ON (ramps up to the set speed)        B  flywheel OFF (coasts)
 *   D-pad L / R   set speed -/+ 100 t/s (400..2400; the plan's shot speed is about 1400 t/s = 3000 rpm)
 *   BACK     (flywheel off) BOTH (default) / ONLY launcher / ONLY launcher2. If one motor is dragged against its own
 *            command (the two fight), the test stops the flywheel and flips launcher2 by itself. Cut-off (0.4 s): a motor
 *            above 3.5 A while its own shaft turns below 400 t/s, or the two encoders disagree (wrong gearbox).
 *   RB (hold)     intake IN (auto-unjams a side-by-side pair)  LB (hold)  intake OUT
 *   RT (hold)     queue toward the flywheel (power = trigger, up to full)
 *   LT (hold)     queue back toward the intake (max 0.5)
 *   with the flywheel OFF only:
 *     X  flip the intake direction   Y  flip the queue direction
 *     D-pad UP  flip launcher2 against launcher   D-pad DOWN  flip both flywheel motors
 * Each shot shows as a speed dip: the screen counts shots, the last dip (%) and how long the wheel took to recover.
 * Every run writes FIRST/v2logs/shoot_<date>.csv on the robot (kept after a restart).
 */
@TeleOp(name = "v2 Intake Queue Shoot Test", group = "v2")
public class V2IntakeShootTest extends LinearOpMode {

    static final double RAMP_TPS = 1000;             // flywheel target ramp, t/s per second (steel disc: no step)
    static final double SPEED_MIN = 400, SPEED_MAX = 2400, SPEED_STEP = 100, SPEED_START = 1400;
    static final double TICKS_PER_REV = 28, DISC_D = 0.096;                    // 5203 1:1 encoder, 96 mm tread
    static final double QUEUE_MAX = 1.0, QUEUE_BACK_MAX = 0.5, INTAKE_POWER = 0.6;   // queue faster than the intake:
                                                                                     // it pulls balls apart (single file)
    // pair-jam unjam: two balls side by side wedge at the lane mouth. Intake current above JAM_A for JAM_SEC while
    // pulling in -> reverse UNJAM_SEC, then pull in again. CALIBRATE JAM_A from the log (free vs wedged).
    static final double JAM_A = 3.0, JAM_SEC = 0.3, UNJAM_SEC = 0.25, UNJAM_POWER = 0.6;
    static final double DIP_START = 0.94, DIP_END = 0.98;      // shot = speed below 94 % of target; recovered at 98 %

    private final boolean[] velMode = new boolean[2];

    /** Speed control while turning, plain zero power (coast) when stopped: a held 0 t/s would brake the disc. */
    private void drive(DcMotorEx m, int k, double tps) {
        if (m == null) return;
        if (tps == 0) {
            if (velMode[k]) {
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                velMode[k] = false;
            }
            m.setPower(0);
        } else {
            if (!velMode[k]) {
                m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                velMode[k] = true;
            }
            m.setVelocity(tps);
        }
    }

    @Override
    public void runOpMode() {
        DcMotorEx fly1 = hardwareMap.tryGet(DcMotorEx.class, V2Config.LAUNCHER);
        DcMotorEx fly2 = hardwareMap.tryGet(DcMotorEx.class, V2Config.LAUNCHER2);
        DcMotorEx queue = hardwareMap.tryGet(DcMotorEx.class, V2Config.QUEUE);
        DcMotorEx intake = hardwareMap.tryGet(DcMotorEx.class, V2Config.INTAKE);
        for (DcMotorEx m : new DcMotorEx[]{fly1, fly2, queue, intake}) {
            if (m != null) {
                m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                m.setPower(0);
            }
        }
        for (DcMotorEx m : new DcMotorEx[]{fly1, fly2}) {
            if (m != null) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // coast, never brake the disc
        }
        for (DcMotorEx m : new DcMotorEx[]{queue, intake}) {
            if (m != null) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        // CAD: the two flywheel motors face each other on one axis (x = -86 / +86), so launcher2 gets the same target with
        // the opposite sign. The fight check below catches a wrong guess.
        boolean flyRev = false, fly2Flip = true, queueRev = false, intakeRev = false;
        double setSpeed = SPEED_START, flyTarget = 0;
        boolean flyOn = false;
        int which = 0;                                   // 0 BOTH, 1 ONLY launcher, 2 ONLY launcher2
        final String[] WHICH = {"BOTH", "ONLY launcher", "ONLY launcher2"};
        double stallSince = -1, fightSince = -1;
        int stallTrips = 0, fightFixes = 0;
        double gearRatioSeen = 0, emptySince = -1, lastSpeedDrop = -10;
        String gearFaster = "", emptyNote = "";
        boolean overSpeedSeen = false;
        double jamSince = -1, unjamUntil = -1;
        int unjams = 0;
        boolean ready = false, inDip = false;
        double dipStart = 0, dipMin = 0, lastDip = 0, lastRecover = 0;
        int shots = 0;
        boolean pA = false, pB = false, pX = false, pY = false, pU = false, pD = false, pL = false, pR = false;
        boolean pBack = false;

        BufferedWriter log = null;
        String logName = "";
        try {
            File dir = new File(AppUtil.FIRST_FOLDER, "v2logs");
            if (!dir.exists() && !dir.mkdirs()) throw new IOException("mkdirs " + dir);
            logName = "shoot_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".csv";
            log = new BufferedWriter(new FileWriter(new File(dir, logName)));
            log.write("t,mode,target,v1,v2,disc,a1,a2,queue,intake,intakeA,shots,dip,stall,fight,unjams\n");
        } catch (IOException e) {
            RobotLog.ee("V2FLY", "log file: %s", e.getMessage());
            log = null;
            logName = "(no log file: " + e.getMessage() + ")";
        }

        while (!isStarted() && !isStopRequested()) {
            telemetry.addLine("v2 Intake Queue Shoot Test - robot on a box, hands clear of the flywheel");
            telemetry.addData("found", "launcher %s, launcher2 %s, indexer %s, intake %s",
                    fly1 != null ? "OK" : "MISSING", fly2 != null ? "OK" : "MISSING",
                    queue != null ? "OK" : "MISSING", intake != null ? "OK" : "MISSING");
            telemetry.addData("log", logName);
            telemetry.update();
            sleep(50);
        }
        ElapsedTime loop = new ElapsedTime();
        double lastFlush = 0;
        while (opModeIsActive()) {
            double dt = Math.min(loop.seconds(), 0.1);
            loop.reset();
            double now = getRuntime();
            boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;
            boolean up = gamepad1.dpad_up, dn = gamepad1.dpad_down, lf = gamepad1.dpad_left, rt = gamepad1.dpad_right;
            if (a && !pA) flyOn = true;
            if (b && !pB) {
                flyOn = false;
                flyTarget = 0;
            }
            if (lf && !pL) {
                setSpeed = Math.max(SPEED_MIN, setSpeed - SPEED_STEP);
                lastSpeedDrop = now;                       // the disc coasts down to the new speed: no over-speed check
            }
            if (rt && !pR) setSpeed = Math.min(SPEED_MAX, setSpeed + SPEED_STEP);
            boolean idle = !flyOn && flyTarget == 0;
            if (idle) {
                if (x && !pX) intakeRev = !intakeRev;
                if (y && !pY) queueRev = !queueRev;
                if (up && !pU) fly2Flip = !fly2Flip;
                if (dn && !pD) flyRev = !flyRev;
                if (gamepad1.back && !pBack) which = (which + 1) % 3;
            }
            pBack = gamepad1.back;
            pA = a; pB = b; pX = x; pY = y; pU = up; pD = dn; pL = lf; pR = rt;

            // flywheel: the target ramps up (and follows D-pad changes down at once); B cuts it
            double want = flyOn ? setSpeed : 0;
            flyTarget = want > flyTarget ? Math.min(want, flyTarget + RAMP_TPS * dt) : want;
            double s1 = flyRev ? -flyTarget : flyTarget;
            double s2 = fly2Flip ? -s1 : s1;
            drive(fly1, 0, which == 2 ? 0 : s1);
            drive(fly2, 1, which == 1 ? 0 : s2);

            double c1 = fly1 != null ? fly1.getCurrent(CurrentUnit.AMPS) : 0;
            double c2 = fly2 != null ? fly2.getCurrent(CurrentUnit.AMPS) : 0;
            double w1 = fly1 != null ? fly1.getVelocity() : 0, w2 = fly2 != null ? fly2.getVelocity() : 0;
            // the disc speed in the throwing direction, from the motors that are driving
            double d1 = flyRev ? -w1 : w1, d2 = (fly2Flip ? -w2 : w2) * (flyRev ? -1 : 1);
            double disc = which == 1 || fly2 == null ? d1 : which == 2 || fly1 == null ? d2 : (d1 + d2) / 2;

            // stall guard, per motor: high current while THAT motor's shaft hardly turns for 0.4 s = cut the flywheel
            boolean stall1 = which != 2 && c1 > 3.5 && Math.abs(w1) < 400;
            boolean stall2 = which != 1 && c2 > 3.5 && Math.abs(w2) < 400;
            // a motor port with nothing plugged in: no current and no encoder ticks while the other one turns the disc.
            // Harmless; switch to the motor that is there and say so.
            boolean empty1 = fly1 == null || (c1 < 0.15 && Math.abs(w1) < 20);
            boolean empty2 = fly2 == null || (c2 < 0.15 && Math.abs(w2) < 20);
            if (which == 0 && flyTarget > 300 && (empty1 ^ empty2) && Math.max(Math.abs(w1), Math.abs(w2)) > 200) {
                if (emptySince < 0) emptySince = now;
                if (now - emptySince > 0.3) {
                    which = empty2 ? 1 : 2;
                    emptyNote = (empty2 ? "launcher2" : "launcher") + " not connected: running "
                            + WHICH[which] + " (BACK to change when stopped)";
                    emptySince = -1;
                }
            } else {
                emptySince = -1;
            }
            // over-speed: a driven motor whose encoder is unplugged reads 0 and goes to full power; the disc then runs
            // far above the set speed on the other encoder
            boolean overSpeed = now - lastSpeedDrop > 4 && Math.max(Math.abs(w1), Math.abs(w2)) > 1.25 * setSpeed + 100;
            // gear check: both are 1:1 motors on one belt, so their encoders must read the same speed. A steady ratio of
            // ~13.7 or ~19.2 means one motor has a 435 / 312 rpm gearbox and the two fight through the belt.
            double r12 = Math.abs(w2) > 1 ? Math.abs(w1) / Math.abs(w2) : 99;
            boolean gearMismatch = which == 0 && Math.min(Math.abs(w1), Math.abs(w2)) > 60
                    && Math.max(Math.abs(w1), Math.abs(w2)) > 300 && (r12 < 0.7 || r12 > 1.4);
            if (flyTarget > 300 && (stall1 || stall2 || gearMismatch || overSpeed)) {
                if (stallSince < 0) stallSince = now;
                if (now - stallSince > 0.4) {
                    flyOn = false;
                    flyTarget = 0;
                    drive(fly1, 0, 0);
                    drive(fly2, 1, 0);
                    stallTrips++;
                    if (gearMismatch) {
                        gearRatioSeen = r12 >= 1 ? r12 : 1 / r12;
                        gearFaster = r12 >= 1 ? "launcher" : "launcher2";
                    }
                    if (overSpeed) overSpeedSeen = true;
                    RobotLog.ii("V2FLY", "cut-off stall1=%b stall2=%b gear=%b over=%b ratio=%.2f", stall1, stall2,
                            gearMismatch, overSpeed, r12);
                    stallSince = -1;
                }
            } else {
                stallSince = -1;
            }
            // fight check: the motors are coupled through the disc, so both encoders always agree. A motor turning against
            // its own command is being dragged by the other one = wrong launcher2 direction. Stop and flip launcher2.
            boolean drag1 = fly1 != null && s1 * w1 < 0 && Math.abs(w1) > 60;
            boolean drag2 = fly2 != null && s2 * w2 < 0 && Math.abs(w2) > 60;
            if (which == 0 && flyTarget > 200 && (drag1 || drag2)) {
                if (fightSince < 0) fightSince = now;
                if (now - fightSince > 0.25) {
                    flyOn = false;
                    flyTarget = 0;
                    drive(fly1, 0, 0);
                    drive(fly2, 1, 0);
                    fly2Flip = !fly2Flip;
                    fightFixes++;
                    fightSince = -1;
                }
            } else {
                fightSince = -1;
            }

            // shot detection: a ball through the wheel = a speed dip below 94 % of the target, recovered at 98 %
            if (!flyOn || flyTarget < setSpeed) {
                ready = false;
                inDip = false;
            } else if (!inDip) {
                if (disc >= DIP_END * setSpeed) ready = true;
                if (ready && disc < DIP_START * setSpeed) {
                    inDip = true;
                    dipStart = now;
                    dipMin = disc;
                }
            } else {
                dipMin = Math.min(dipMin, disc);
                if (disc >= DIP_END * setSpeed) {
                    inDip = false;
                    shots++;
                    lastDip = 100 * (1 - dipMin / setSpeed);
                    lastRecover = now - dipStart;
                    RobotLog.ii("V2FLY", "shot %d target=%.0f dip=%.1f%% recover=%.2fs", shots, setSpeed, lastDip, lastRecover);
                }
            }

            double qp = 0;
            if (gamepad1.right_trigger > 0.05) qp = gamepad1.right_trigger * QUEUE_MAX;
            else if (gamepad1.left_trigger > 0.05) qp = -gamepad1.left_trigger * QUEUE_BACK_MAX;
            if (queue != null) queue.setPower(queueRev ? -qp : qp);
            double ip = gamepad1.right_bumper ? INTAKE_POWER : gamepad1.left_bumper ? -INTAKE_POWER : 0;
            double ia = intake != null ? intake.getCurrent(CurrentUnit.AMPS) : 0;
            if (unjamUntil > now) {
                ip = -UNJAM_POWER;                                   // knocking one ball of the pair back
            } else if (ip > 0 && ia > JAM_A) {
                if (jamSince < 0) jamSince = now;
                if (now - jamSince > JAM_SEC) {
                    unjamUntil = now + UNJAM_SEC;
                    unjams++;
                    jamSince = -1;
                }
            } else {
                jamSince = -1;
            }
            if (intake != null) intake.setPower(intakeRev ? -ip : ip);

            if (log != null && (flyTarget > 0 || Math.abs(disc) > 50 || ip != 0 || qp != 0)) {
                try {
                    log.write(String.format(Locale.US, "%.3f,%s,%.0f,%.0f,%.0f,%.0f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%.1f,%d,%d,%d\n",
                            now, WHICH[which], flyTarget, w1, w2, disc, c1, c2, qp, ip, ia, shots, lastDip, stallTrips,
                            fightFixes, unjams));
                    if (now - lastFlush > 1) {
                        log.flush();
                        lastFlush = now;
                    }
                } catch (IOException e) {
                    log = null;
                }
            }

            double rpm = disc / TICKS_PER_REV * 60;
            double tread = Math.abs(disc) / TICKS_PER_REV * Math.PI * DISC_D;
            telemetry.addData("Flywheel", "%s  set %.0f t/s (%.0f rpm, D-pad L/R)  motors: %s (BACK)", flyOn ? "ON" : "OFF",
                    setSpeed, setSpeed / TICKS_PER_REV * 60, WHICH[which]);
            telemetry.addData("Speed", "%.0f t/s = %.0f rpm  (%.0f%% of set)  tread %.1f m/s", disc, rpm,
                    setSpeed > 0 ? 100 * disc / setSpeed : 0, tread);
            telemetry.addData("Shots", "%d   last dip %.1f%%   recovered in %.2f s", shots, lastDip, lastRecover);
            telemetry.addData("Current A", "launcher %.1f   launcher2 %.1f", c1, c2);
            if (stallTrips > 0) {
                telemetry.addLine("!! STALL CUT-OFF tripped " + stallTrips + "x: the flywheel was stopped to protect the motors");
            }
            if (!emptyNote.isEmpty()) telemetry.addLine("NOTE: " + emptyNote);
            if (overSpeedSeen) {
                telemetry.addLine("!! OVER-SPEED cut-off: a flywheel motor's encoder cable is probably unplugged");
            }
            if (gearRatioSeen > 0) {
                telemetry.addLine(String.format(Locale.US, "!! GEARBOX MISMATCH: %s's encoder turns %.1fx faster than the other."
                        + " One motor is not a 6000 rpm 1:1 motor (13.7x = 435 rpm). Check the labels, swap it.",
                        gearFaster, gearRatioSeen));
            }
            if (flyTarget > 300 && Math.max(c1, c2) > 4.0 && Math.abs(disc) < 600) {
                telemetry.addLine("!! HIGH CURRENT, LOW SPEED: motors fighting or the wheel is stuck - press B NOW");
            }
            if (fightFixes > 0) {
                telemetry.addLine("!! The motors were fighting: launcher2 direction flipped " + fightFixes
                        + "x automatically. Press A again.");
            }
            if (which == 0 && flyTarget > 600 && c1 > 0.5 && c2 > 0.5) {
                telemetry.addData("Sharing", "launcher %.0f%% / launcher2 %.0f%% of the current (both near 50%% = good)",
                        100 * c1 / (c1 + c2), 100 * c2 / (c1 + c2));
            } else if (which == 0 && flyTarget > 600 && Math.max(c1, c2) > 0.8 && Math.min(c1, c2) < 0.2) {
                telemetry.addLine("!! Only one motor draws current: check the other motor's power cable");
            }
            if (flyOn && flyTarget >= setSpeed && disc < 0.9 * setSpeed && !inDip) {
                telemetry.addLine("!! The wheel can't reach the set speed: battery low, or too much friction");
            }
            telemetry.addData("Queue", "power %.2f%s (RT forward, LT back)", qp, queueRev ? " [flipped]" : "");
            telemetry.addData("Intake", "power %.2f  %.1f A%s (RB in, LB out)  auto-unjams %d", ip, ia,
                    intakeRev ? " [flipped]" : "", unjams);
            telemetry.addData("Directions to note", "flywheel %s, launcher2 %s, queue %s, intake %s",
                    flyRev ? "REVERSE" : "FORWARD", fly2Flip ? "opposite to launcher" : "same as launcher",
                    queueRev ? "REVERSE" : "FORWARD", intakeRev ? "REVERSE" : "FORWARD");
            telemetry.addData("Battery", "%.1f V", hardwareMap.voltageSensor.iterator().next().getVoltage());
            telemetry.addLine(idle ? "X / Y / D-pad UP / DOWN flip directions" : "B = stop the flywheel before flipping");
            telemetry.update();
        }
        drive(fly1, 0, 0);
        drive(fly2, 1, 0);
        for (DcMotorEx m : new DcMotorEx[]{queue, intake}) {
            if (m != null) m.setPower(0);
        }
        if (log != null) {
            try {
                log.close();
            } catch (IOException ignored) {
            }
        }
    }
}
