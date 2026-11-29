package org.firstinspires.ftc.teamcode.v2;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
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
 * v2 Intake-Queue-Shoot Test: the ball-through test with 3 motors: intake, queue and ONE flywheel motor (`launcher`,
 * a 1:1 / 6000 rpm motor on Control Hub port 2). Nothing else needs to be in the configuration. Robot on a box, a net
 * or a wall in front of the flywheel.
 *
 * The flywheel runs on SPEED control: the hub holds the set speed, so it doesn't sag with the battery or after a ball.
 *
 * Controls (gamepad 1):
 *   A        flywheel ON (ramps up to the set speed)        B  flywheel OFF (coasts)
 *   D-pad L / R   set speed -/+ 100 t/s (400..2400; the plan's shot speed is about 1400 t/s = 3000 rpm)
 *   RB (hold)     intake IN (auto-unjams a side-by-side pair)  LB (hold)  intake OUT
 *   RT (hold)     queue toward the flywheel (power = trigger, up to full)
 *   LT (hold)     queue back toward the intake (max 0.5)
 *   with the flywheel OFF and stopped only:
 *     X  flip the intake direction   Y  flip the queue direction   D-pad DOWN  flip the flywheel direction
 * The motor is never asked to go slower than the disc (speed control would brake it hard): pressing A while the disc
 * still coasts ramps on from its speed, and after D-pad LEFT the motor coasts until the disc is down to the new speed.
 * Safety cut-offs (flywheel stops, the screen says why):
 *   STALL       above 3.5 A below 400 t/s and gaining less than 80 t/s in 0.8 s (a heavy disc spinning up draws a lot
 *               of current at low speed too, but keeps gaining)
 *   OVER-SPEED  far above the set speed (should not happen on speed control)
 *   NO ENCODER  current flows but the encoder reads 0 for 0.5 s (encoder cable out: speed control would run at full
 *               power)
 * Each shot shows as a speed dip: the screen counts shots, the last dip (%) and how long the wheel took to recover.
 * Every run writes FIRST/v2logs/shoot_<date>.csv on the robot (kept after a restart).
 */
@TeleOp(name = "v2 Intake Queue Shoot Test", group = "v2")
public class V2IntakeShootTest extends LinearOpMode {

    static final double RAMP_TPS = 500;              // flywheel target ramp, t/s per second: the steel disc is heavy,
                                                     // 1000 t/s/s took ~7 A on one motor (log 28 Nov)
    static final double SPEED_MIN = 400, SPEED_MAX = 2400, SPEED_STEP = 100, SPEED_START = 1400;
    static final double TICKS_PER_REV = 28, DISC_D = 0.096;                    // 5203 1:1 encoder, 96 mm tread
    static final double QUEUE_MAX = 1.0, QUEUE_BACK_MAX = 0.5, INTAKE_POWER = 0.6;   // queue faster than the intake:
                                                                                     // it pulls balls apart (single file)
    // pair-jam unjam: two balls side by side wedge at the lane mouth. Intake current above JAM_A for JAM_SEC while
    // pulling in -> reverse UNJAM_SEC, then pull in again. CALIBRATE JAM_A from the log (free vs wedged).
    static final double JAM_A = 3.0, JAM_SEC = 0.3, UNJAM_SEC = 0.25, UNJAM_POWER = 0.6;
    static final double DIP_START = 0.94, DIP_END = 0.98;      // shot = speed below 94 % of target; recovered at 98 %
    static final double STALL_A = 3.5, STALL_TPS = 400, STALL_WINDOW = 0.8, STALL_GAIN = 80;

    private boolean velMode = false;

    /** Speed control while turning, plain zero power (coast) when stopped: a held 0 t/s would brake the disc. */
    private void drive(DcMotorEx m, double tps) {
        if (m == null) return;
        if (tps == 0) {
            if (velMode) {
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                velMode = false;
            }
            m.setPower(0);
        } else {
            if (!velMode) {
                m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                velMode = true;
            }
            m.setVelocity(tps);
        }
    }

    @Override
    public void runOpMode() {
        DcMotorEx fly = hardwareMap.tryGet(DcMotorEx.class, V2Config.LAUNCHER);
        DcMotorEx queue = hardwareMap.tryGet(DcMotorEx.class, V2Config.QUEUE);
        DcMotorEx intake = hardwareMap.tryGet(DcMotorEx.class, V2Config.INTAKE);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next() : null;
        for (DcMotorEx m : new DcMotorEx[]{fly, queue, intake}) {
            if (m != null) {
                m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                m.setPower(0);
            }
        }
        if (fly != null) fly.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // coast, never brake the disc
        for (DcMotorEx m : new DcMotorEx[]{queue, intake}) {
            if (m != null) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        boolean flyRev = false, queueRev = false, intakeRev = false;
        double setSpeed = SPEED_START, flyTarget = 0;
        boolean flyOn = false, coast = false;
        int cutOffs = 0;
        String cutReason = "";
        double lowSince = -1, lowStartW = 0, overSince = -1, noEncSince = -1;
        double jamSince = -1, unjamUntil = -1;
        int unjams = 0;
        boolean ready = false, inDip = false;
        double dipStart = 0, dipMin = 0, lastDip = 0, lastRecover = 0;
        int shots = 0;
        boolean pA = false, pB = false, pX = false, pY = false, pD = false, pL = false, pR = false;

        BufferedWriter log = null;
        String logName;
        try {
            File dir = new File(AppUtil.FIRST_FOLDER, "v2logs");
            if (!dir.exists() && !dir.mkdirs()) throw new IOException("mkdirs " + dir);
            logName = "shoot_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".csv";
            log = new BufferedWriter(new FileWriter(new File(dir, logName)));
            log.write("t,target,speed,amps,queue,intake,intakeA,shots,dip,cutoffs,unjams\n");
        } catch (IOException e) {
            RobotLog.ee("V2FLY", "log file: %s", e.getMessage());
            logName = "(no log file: " + e.getMessage() + ")";
        }

        while (!isStarted() && !isStopRequested()) {
            telemetry.addLine("v2 Intake Queue Shoot Test (1 flywheel motor) - robot on a box, hands clear of the flywheel");
            telemetry.addData("found", "launcher %s, indexer %s, intake %s", fly != null ? "OK" : "MISSING",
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
            boolean dn = gamepad1.dpad_down, lf = gamepad1.dpad_left, rt = gamepad1.dpad_right;
            double w = fly != null ? fly.getVelocity() : 0;
            double absW = Math.abs(w);
            double speed = flyRev ? -w : w;                 // + = the throwing direction
            if (a && !pA && !flyOn) {
                flyOn = true;
                flyTarget = Math.max(0, Math.min(setSpeed, speed));   // still coasting: ramp on from the disc's speed
                if (speed > setSpeed) coast = true;
            }
            if (b && !pB) {
                flyOn = false;
                flyTarget = 0;
                coast = false;
            }
            if (lf && !pL) {
                setSpeed = Math.max(SPEED_MIN, setSpeed - SPEED_STEP);
                if (flyOn && speed > setSpeed) coast = true;          // coast down to the new speed, don't brake
            }
            if (rt && !pR) setSpeed = Math.min(SPEED_MAX, setSpeed + SPEED_STEP);
            // directions flip only with the wheel stopped: driving against a spinning disc draws more than stall current
            boolean idle = !flyOn && flyTarget == 0 && absW < 50;
            if (idle) {
                if (x && !pX) intakeRev = !intakeRev;
                if (y && !pY) queueRev = !queueRev;
                if (dn && !pD) flyRev = !flyRev;
            }
            pA = a; pB = b; pX = x; pY = y; pD = dn; pL = lf; pR = rt;

            // flywheel: the target ramps up and follows a lower set speed at once; B cuts it. The motor is never asked
            // to go slower than the disc (speed control would brake it hard): after the target is lowered below the
            // disc's speed it coasts (latched) until the disc is down to the target.
            double want = flyOn ? setSpeed : 0;
            flyTarget = want > flyTarget ? Math.min(want, flyTarget + RAMP_TPS * dt) : want;
            if (coast && (flyTarget == 0 || speed <= flyTarget + 10)) coast = false;
            boolean coasting = coast;
            drive(fly, coasting ? 0 : flyRev ? -flyTarget : flyTarget);

            double amps = fly != null ? fly.getCurrent(CurrentUnit.AMPS) : 0;

            // STALL: high current at low speed and not gaining speed
            String cut = "";
            if (flyTarget > 300 && amps > STALL_A && absW < STALL_TPS) {
                if (lowSince < 0) {
                    lowSince = now;
                    lowStartW = absW;
                } else if (now - lowSince > STALL_WINDOW) {
                    if (absW - lowStartW < STALL_GAIN) {
                        cut = "STALL: high current and the wheel is not speeding up (stuck, or rubbing)";
                    } else {
                        lowSince = now;                    // still speeding up: check the next window
                        lowStartW = absW;
                    }
                }
            } else {
                lowSince = -1;
            }
            // OVER-SPEED: well above the set speed for 0.4 s while the motor is driving (coasting down doesn't count)
            if (flyTarget > 300 && !coasting && absW > 1.25 * setSpeed + 100) {
                if (overSince < 0) overSince = now;
                if (now - overSince > 0.4) cut = "OVER-SPEED: the wheel ran far above the set speed";
            } else {
                overSince = -1;
            }
            // NO ENCODER: current flows but the encoder reads nothing for 0.5 s
            if (flyTarget > 300 && amps > 1.0 && absW < 20) {
                if (noEncSince < 0) noEncSince = now;
                if (now - noEncSince > 0.5) cut = "NO ENCODER: current but no speed reading - check the encoder cable";
            } else {
                noEncSince = -1;
            }
            if (!cut.isEmpty()) {
                flyOn = false;
                flyTarget = 0;
                coast = false;
                drive(fly, 0);
                cutOffs++;
                cutReason = cut;
                lowSince = -1;
                overSince = -1;
                noEncSince = -1;
                RobotLog.ii("V2FLY", "cut-off: %s (speed %.0f, %.2f A)", cut, w, amps);
            }

            // shot detection: a ball through the wheel = a speed dip below 94 % of the target, recovered at 98 %
            if (!flyOn || flyTarget < setSpeed) {
                ready = false;
                inDip = false;
            } else if (!inDip) {
                if (speed >= DIP_END * setSpeed) ready = true;
                if (ready && speed < DIP_START * setSpeed) {
                    inDip = true;
                    dipStart = now;
                    dipMin = speed;
                }
            } else {
                dipMin = Math.min(dipMin, speed);
                if (speed >= DIP_END * setSpeed) {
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

            if (log != null && (flyTarget > 0 || absW > 50 || ip != 0 || qp != 0)) {
                try {
                    log.write(String.format(Locale.US, "%.3f,%.0f,%.0f,%.2f,%.2f,%.2f,%.2f,%d,%.1f,%d,%d\n",
                            now, flyTarget, speed, amps, qp, ip, ia, shots, lastDip, cutOffs, unjams));
                    if (now - lastFlush > 1) {
                        log.flush();
                        lastFlush = now;
                    }
                } catch (IOException e) {
                    log = null;
                }
            }

            telemetry.addData("Flywheel", "%s  set %.0f t/s = %.0f rpm (D-pad L/R)", flyOn ? "ON" : "OFF", setSpeed,
                    setSpeed / TICKS_PER_REV * 60);
            telemetry.addData("Speed", "%.0f t/s = %.0f rpm  (%.0f%% of set)  tread %.1f m/s  %.1f A", speed,
                    speed / TICKS_PER_REV * 60, 100 * speed / setSpeed,
                    Math.abs(speed) / TICKS_PER_REV * Math.PI * DISC_D, amps);
            telemetry.addData("Shots", "%d   last dip %.1f%%   recovered in %.2f s", shots, lastDip, lastRecover);
            if (cutOffs > 0) telemetry.addLine("!! CUT-OFF (" + cutOffs + "x): " + cutReason);
            if (flyOn && flyTarget >= setSpeed && speed < 0.9 * setSpeed && !inDip) {
                telemetry.addLine("!! The wheel is below the set speed: still spinning up, battery low, or friction");
            }
            telemetry.addData("Queue", "power %.2f%s (RT forward, LT back)", qp, queueRev ? " [flipped]" : "");
            telemetry.addData("Intake", "power %.2f  %.1f A%s (RB in, LB out)  auto-unjams %d", ip, ia,
                    intakeRev ? " [flipped]" : "", unjams);
            telemetry.addData("Directions to note", "flywheel %s, queue %s, intake %s",
                    flyRev ? "REVERSE" : "FORWARD", queueRev ? "REVERSE" : "FORWARD", intakeRev ? "REVERSE" : "FORWARD");
            if (battery != null) telemetry.addData("Battery", "%.1f V", battery.getVoltage());
            telemetry.addLine(idle ? "X / Y / D-pad DOWN flip directions"
                    : "Directions flip only when the flywheel is OFF and has stopped turning");
            telemetry.update();
        }
        drive(fly, 0);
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
