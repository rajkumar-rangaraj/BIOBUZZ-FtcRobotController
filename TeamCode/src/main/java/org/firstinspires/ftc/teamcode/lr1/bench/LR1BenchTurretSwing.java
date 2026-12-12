package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretGuard;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Turret;

import java.util.Locale;

/**
 * Turret swing test (11 Dec, coach): 90 deg either side of the mark, SLOWLY. Only the turret moves. 13 Dec: HOME =
 * FRONT - the mark is 0 = shooter straight over the intake, the soft limits -90 / +90 (TurretMath). Turn the turret by
 * hand onto the alignment mark (over the intake) and press X - in INIT or after START (while stopped). D-pad left =
 * -90, D-pad right = +90 (goals clamped to the soft limits), A = back to the mark (0), Y = keep swinging -90 <-> +90,
 * B = stop, D-pad up / down = faster / slower (10 .. 90 deg/s).
 * <p>
 * Speed control, not a ramped position target (v1 sat at the 0.10 friction floor and the encoder watchdog stopped it
 * before it moved): the power starts at 0.12 and climbs 0.8 / s until the turret moves (breakaway well inside the
 * 0.40 s watchdog), then a slow integral loop holds the chosen speed, slowing down over the last 15 deg. Every power
 * still goes through Turret.drive: soft limits, speed cap, current cut-off, encoder watchdog. Moving the wrong way for
 * 0.15 s (motor / encoder reversed) latches a stop. Every loop is logged to /sdcard/lr1/turretswing_*.csv.
 */
@TeleOp(name = "LR1 Turret Swing 90 (slow)", group = "LR1 Bench")
public class LR1BenchTurretSwing extends LinearOpMode {
    static final double SWING_DEG = 90.0, DEADBAND_DEG = 1.5, RESTART_DEG = 4.0, SLOW_IN_DEG = 15.0, MIN_V = 8.0;
    static final double P_START = 0.12, P_MIN = 0.06, BREAK_RATE = 0.8, KI = 0.008, MOVING_V = 3.0;
    static final double WRONG_V = 5.0, WRONG_S = 0.15, SWING_PAUSE_S = 0.5;

    /** SWING_DEG to one side of the mark (dir -1 / +1), never past a soft limit */
    static double goalFor(int dir) {
        return TurretMath.clampToSoftLimits(TurretMath.MARK_DEG + dir * SWING_DEG);
    }

    @Override
    public void runOpMode() {
        LR1Hardware hw = new LR1Hardware(hardwareMap);
        Turret turret = new Turret(hw.turret);
        CsvLog log = null;
        try {
            while (opModeInInit()) {
                hw.refresh();
                if (gamepad1.xWasPressed() || gamepad2.xWasPressed()) {
                    turret.zeroOnMark(hw::refresh);
                }
                telemetry.addLine("TURRET SWING 90 - only the turret moves. Keep hands and cables clear.");
                telemetry.addData("Turret", !turret.present() ? "NOT CONFIGURED ('turret')" : turret.zeroed()
                        ? String.format(Locale.US, "ZEROED (%.1f deg) - press START", turret.deg())
                        : "NOT zeroed: turn it BY HAND onto the mark (over the intake), press X");
                telemetry.addLine("RUN: D-pad L = " + (int) goalFor(-1) + " | D-pad R = " + (int) goalFor(1) + " | A = "
                        + (int) TurretMath.MARK_DEG + " | Y = swing | B = stop | D-pad up/down = speed");
                telemetry.update();
            }
            if (isStopRequested()) {
                return;
            }
            log = new CsvLog("turretswing", "t", "active", "goal", "deg", "err", "vel", "vStar", "p", "cmd", "sent",
                    "amps", "fault", "zeroed", "note");
            ElapsedTime clock = new ElapsedTime();
            double mark = TurretMath.MARK_DEG, goal = mark, speed = 30.0, p = P_START, lastT = 0;
            double wrongSince = Double.NaN, arrivedAt = Double.NaN;
            boolean active = false, swing = false, arrived = false, wrongWay = false;
            String note = "";
            while (opModeIsActive()) {
                hw.refresh();
                double t = clock.seconds(), dt = Math.min(0.1, t - lastT);
                lastT = t;
                boolean l = gamepad1.dpadLeftWasPressed() | gamepad2.dpadLeftWasPressed();
                boolean r = gamepad1.dpadRightWasPressed() | gamepad2.dpadRightWasPressed();
                boolean a = gamepad1.aWasPressed() | gamepad2.aWasPressed();
                boolean y = gamepad1.yWasPressed() | gamepad2.yWasPressed();
                boolean b = gamepad1.bWasPressed() | gamepad2.bWasPressed();
                boolean x = gamepad1.xWasPressed() | gamepad2.xWasPressed();
                if (gamepad1.dpadUpWasPressed() | gamepad2.dpadUpWasPressed()) {
                    speed = Math.min(90, speed + 10);
                }
                if (gamepad1.dpadDownWasPressed() | gamepad2.dpadDownWasPressed()) {
                    speed = Math.max(10, speed - 10);
                }
                if (b) {
                    active = false;
                    swing = false;
                    note = "B stop";
                }
                if (x && (!active || turret.guard().fault() != TurretGuard.Fault.NONE)) {   // re-zero (clears a fault)
                    active = false;
                    swing = false;
                    turret.zeroOnMark(hw::refresh);
                    wrongWay = false;
                    note = "zeroed (X)";
                }
                if ((l || r || a || y) && turret.zeroed() && !wrongWay) {
                    active = true;
                    swing = y;
                    goal = l ? goalFor(-1) : r ? goalFor(1) : y ? goalFor(-1) : mark;
                    arrived = false;
                    arrivedAt = Double.NaN;
                    p = P_START;
                    note = "go " + (int) goal;
                }

                double deg = turret.deg(), vel = turret.velDegS(), err = goal - deg, vStar = 0, cmd = 0, sent;
                boolean faulted = turret.guard().fault() != TurretGuard.Fault.NONE;
                if (active && turret.zeroed() && !faulted && !wrongWay && !Double.isNaN(deg)) {
                    if (arrived && Math.abs(err) > RESTART_DEG) {
                        arrived = false;
                        p = P_START;
                    }
                    if (!arrived && Math.abs(err) < DEADBAND_DEG) {
                        arrived = true;
                        arrivedAt = t;
                    }
                    if (arrived && swing && t - arrivedAt >= SWING_PAUSE_S) {
                        goal = goal < mark ? goalFor(1) : goalFor(-1);
                        arrived = false;
                        p = P_START;
                        err = goal - deg;
                    }
                    if (!arrived) {
                        double dir = Math.signum(err), along = Double.isNaN(vel) ? 0 : vel * dir;
                        vStar = Math.min(speed, Math.max(MIN_V, speed * Math.abs(err) / SLOW_IN_DEG));
                        if (along < -WRONG_V) {
                            if (Double.isNaN(wrongSince)) {
                                wrongSince = t;
                            } else if (t - wrongSince >= WRONG_S) {
                                wrongWay = true;
                                active = false;
                                note = "WRONG DIRECTION";
                            }
                        } else {
                            wrongSince = Double.NaN;
                        }
                        p += (along < MOVING_V ? BREAK_RATE : KI * (vStar - along)) * dt;
                        p = Math.max(P_MIN, Math.min(LR1Config.TURRET_POWER_CAP, p));
                        cmd = wrongWay ? 0 : dir * p;
                    }
                }
                if (active && turret.zeroed()) {
                    sent = turret.drive(t, cmd, true);
                } else {
                    turret.stop();
                    sent = 0;
                }
                log.row(t, active ? 1 : 0, goal, deg, err, vel, vStar, p, cmd, sent, turret.lastAmps(),
                        turret.guard().fault(), turret.zeroed() ? 1 : 0, note);
                note = "";

                String status;
                if (!turret.present()) {
                    status = "Turret NOT CONFIGURED ('turret')";
                } else if (!turret.zeroed()) {
                    status = "NOT ZEROED: turn it BY HAND onto the mark (over the intake), then press X";
                } else if (wrongWay) {
                    status = "STOPPED: it turned the WRONG WAY (motor or encoder reversed). Tell the coach / programmer.";
                } else if (faulted) {
                    status = "STOPPED BY SAFETY: " + turret.guard().reason()
                            + (turret.guard().fault() == TurretGuard.Fault.ENCODER
                            ? " (or it did not move even at 0.35 power: turret stuck / cable caught?)" : "")
                            + " - fix it, put it on the mark, press X";
                } else if (!active) {
                    status = "READY - D-pad L = " + (int) goalFor(-1) + " | D-pad R = " + (int) goalFor(1) + " | A = "
                            + (int) TurretMath.MARK_DEG + " | Y = swing";
                } else {
                    status = (arrived ? "AT " : "MOVING TO ") + (int) goal + (swing ? " (swing)" : "");
                }
                telemetry.addLine(status);
                telemetry.addData("Angle", Double.isNaN(deg) ? "-" : String.format(Locale.US, "%.1f deg (goal %.0f)", deg, goal));
                telemetry.addData("Speed", "%.0f deg/s now | set %.0f (D-pad up/down)", Double.isNaN(vel) ? 0 : Math.abs(vel), speed);
                telemetry.addData("Power / amps", "%.2f / %.2f", sent, turret.lastAmps());
                telemetry.addData("Log", log.status());
                telemetry.addLine("B = stop | X (stopped, on the mark) = zero again");
                telemetry.update();
            }
        } finally {
            turret.stop();
            hw.stopAll();
            if (log != null) {
                log.close();
            }
        }
    }
}
