package org.firstinspires.ftc.teamcode.lr1.bench;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxServoController;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoController;
import com.qualcomm.robotcore.hardware.ServoControllerEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * KICKER ONLY test (10 Dec: the kicker stopped turning). Nothing else moves: no flywheel, indexer, collector, gate.
 * It does NOT use LR1Hardware / ShootRig - only the plain FTC SDK - so it separates "our code" from "servo / port".
 *
 * Two modes (X toggles, or MODE on the dashboard group "KickerTestWeb"):
 *   DEVICE = the configured Continuous Rotation Servo "kicker" (config: Control Hub port 4), plain setPower.
 *   PORT   = writes the Control Hub servo port PORT directly (ignores the config): move the kicker plug to another
 *            port (0..3) and test it there without changing the config. Port 5 (the gate) is refused.
 *
 * Gamepad 1 or 2: RT = forward (how far pressed), LT = backward, A = full forward on / off, B = stop,
 * D-pad left / right = PORT -1 / +1, X = mode, Y = re-send everything (forget the SDK's servo cache).
 * Dashboard (KickerTestWeb): POWER (-1..1, used when no trigger is pressed), MODE, PORT, PWM_MIN_US / PWM_MAX_US.
 */
@Config("KickerTestWeb")
@TeleOp(name = "LR1 Kicker Test (only kicker)", group = "LR1 Bench")
public class LR1BenchKickerTest extends LinearOpMode {
    /** dashboard power -1..1 (gamepad triggers / A override it) */
    public static double POWER = 0.0;
    /** DEVICE (configured "kicker") or PORT (Control Hub port PORT, raw) */
    public static String MODE = "DEVICE";
    /** PORT mode: Control Hub servo port 0..4 (5 = the gate, refused) */
    public static int PORT = 4;
    /** pulse range: 500..2500 = goBILDA full range (what the robot code uses); try 1000..2000 (standard) too */
    public static double PWM_MIN_US = 500;
    public static double PWM_MAX_US = 2500;

    static final String KICKER = "kicker";
    static final String HUB = "Control Hub";
    static final int GATE_PORT = 5;

    @Override
    public void runOpMode() {
        Telemetry tm = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        WebCfg cfg = new WebCfg("KickerTestWeb");

        CRServo kicker = hardwareMap.tryGet(CRServo.class, KICKER);
        if (kicker != null) {                    // DEVICE mode: same direction as the robot code (PORT mode is raw)
            kicker.setDirection(org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.KICKER_REVERSED
                    ? com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE
                    : com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD);
        }
        ServoController hub = hardwareMap.tryGet(ServoController.class, HUB);
        forgetCache(kicker, hub);

        boolean portMode = "PORT".equalsIgnoreCase(cfg.str("MODE", MODE));
        int port = clampPort(cfg.integer("PORT", PORT));
        int webPort = port;
        String webMode = cfg.str("MODE", MODE);
        boolean full = false, lastA = false, lastX = false, lastY = false, lastL = false, lastR = false;
        int usedPort = -1;                       // the raw port we enabled last (PORT mode)
        double lastMin = Double.NaN, lastMax = Double.NaN;
        int resends = 0;
        boolean wasPortMode = false;

        while (opModeInInit()) {
            tm.addLine("KICKER ONLY TEST - nothing else moves. Hands clear of the kicker.");
            tm.addLine("RT fwd / LT back / A full on-off / B stop / X mode / D-pad L-R port / Y re-send");
            tm.addData("kicker (config)", kicker == null ? "NOT FOUND (needs a Continuous Rotation Servo 'kicker')"
                    : kicker.getConnectionInfo());
            tm.addData("Control Hub servo controller", hub == null ? "NOT FOUND" : hub.getConnectionInfo());
            tm.update();
        }

        try {
            while (opModeIsActive()) {
                boolean a = gamepad1.a || gamepad2.a, x = gamepad1.x || gamepad2.x, y = gamepad1.y || gamepad2.y;
                boolean l = gamepad1.dpad_left || gamepad2.dpad_left, r = gamepad1.dpad_right || gamepad2.dpad_right;
                boolean b = gamepad1.b || gamepad2.b;

                // ---- mode / port (gamepad edges, or a dashboard change) ----
                String m = cfg.str("MODE", MODE);
                if (!m.equalsIgnoreCase(webMode)) {
                    webMode = m;
                    portMode = "PORT".equalsIgnoreCase(m);
                }
                if (x && !lastX) {
                    portMode = !portMode;
                }
                int wp = clampPort(cfg.integer("PORT", PORT));
                if (wp != webPort) {
                    webPort = wp;
                    port = wp;
                }
                if (l && !lastL) {
                    port = clampPort(port - 1);
                }
                if (r && !lastR) {
                    port = clampPort(port + 1);
                }
                if (a && !lastA) {
                    full = !full;
                }
                if (b) {
                    full = false;
                }
                if (y && !lastY) {
                    forgetCache(kicker, hub);
                    lastMin = Double.NaN;            // re-send the range too
                    resends++;
                }
                lastA = a;
                lastX = x;
                lastY = y;
                lastL = l;
                lastR = r;

                // ---- power: trigger > A latch > dashboard ----
                double rt = Math.max(gamepad1.right_trigger, gamepad2.right_trigger);
                double lt = Math.max(gamepad1.left_trigger, gamepad2.left_trigger);
                double p = b ? 0 : rt > 0.05 ? rt : lt > 0.05 ? -lt : full ? 1.0 : cfg.num("POWER", POWER);
                p = Math.max(-1, Math.min(1, p));
                double min = cfg.num("PWM_MIN_US", PWM_MIN_US), max = cfg.num("PWM_MAX_US", PWM_MAX_US);
                if (!(min >= 400 && max <= 2600 && max > min + 100)) {
                    min = 500;
                    max = 2500;
                }
                boolean rangeChanged = min != lastMin || max != lastMax;
                lastMin = min;
                lastMax = max;
                double pulse = min + (p + 1) / 2 * (max - min);
                String sent, pwm;

                if (!portMode) {
                    // ---- DEVICE: exactly what the robot code does, minus everything else ----
                    if (usedPort >= 0 && hub instanceof ServoControllerEx) {
                        stopPort((ServoControllerEx) hub, usedPort);
                        usedPort = -1;
                    }
                    if (kicker == null) {
                        sent = "no 'kicker' in the config";
                        pwm = "-";
                    } else {
                        if (kicker instanceof CRServoImplEx) {
                            CRServoImplEx k = (CRServoImplEx) kicker;
                            if (rangeChanged) {
                                k.setPwmRange(new PwmControl.PwmRange(min, max));
                            }
                            k.setPower(p);
                            if (!k.isPwmEnabled()) {
                                k.setPwmEnable();
                            }
                            pwm = k.isPwmEnabled() ? "PWM on" : "PWM OFF";
                        } else {
                            kicker.setPower(p);
                            pwm = "? (not a CRServoImplEx)";
                        }
                        sent = String.format("setPower %+.2f -> %.0f us on %s", p, pulse, kicker.getConnectionInfo());
                    }
                } else {
                    // ---- PORT: raw pulse on one Control Hub port, the config is ignored ----
                    if (!wasPortMode && kicker instanceof CRServoImplEx) {   // once, on entering PORT mode
                        kicker.setPower(0);
                        ((CRServoImplEx) kicker).setPwmDisable();   // port 4 quiet while another port is tested
                        rangeChanged = true;
                    }
                    if (!(hub instanceof ServoControllerEx)) {
                        sent = "Control Hub servo controller not found";
                        pwm = "-";
                    } else {
                        ServoControllerEx sc = (ServoControllerEx) hub;
                        if (usedPort >= 0 && usedPort != port) {
                            stopPort(sc, usedPort);
                            rangeChanged = true;
                        }
                        usedPort = port;
                        if (rangeChanged) {
                            sc.setServoPwmRange(port, new PwmControl.PwmRange(min, max));
                        }
                        sc.setServoPosition(port, (p + 1) / 2);   // position FIRST, then PWM (b339031)
                        if (!sc.isServoPwmEnabled(port)) {
                            sc.setServoPwmEnable(port);
                        }
                        pwm = sc.isServoPwmEnabled(port) ? "PWM on" : "PWM OFF";
                        sent = String.format("port %d  position %.3f -> %.0f us", port, (p + 1) / 2, pulse);
                    }
                }

                wasPortMode = portMode;
                tm.addData("MODE", portMode ? "PORT (raw Control Hub port, config ignored)  - X to switch"
                        : "DEVICE (configured 'kicker')  - X to switch");
                if (portMode) {
                    tm.addData("PORT", "%d  (D-pad left / right; 5 = gate, refused)", port);
                }
                tm.addData("Power", "%+.2f  %s", p, rt > 0.05 ? "(RT)" : lt > 0.05 ? "(LT)" : full ? "(A: full on)"
                        : "(dashboard POWER)");
                tm.addData("Sent", sent);
                tm.addData("PWM", pwm);
                tm.addData("Pulse range", "%.0f .. %.0f us (stop = %.0f us)", min, max, (min + max) / 2);
                tm.addData("Y re-sends", resends);
                tm.addLine("Spins here but not on port 4 = port 4 is bad. Spins nowhere = check the servo's mode /"
                        + " power with the programmer. Spins in PORT 4 but not DEVICE = config / code.");
                tm.update();
            }
        } finally {
            if (kicker != null) {
                kicker.setPower(0);
            }
            if (usedPort >= 0 && hub instanceof ServoControllerEx) {
                stopPort((ServoControllerEx) hub, usedPort);
            }
        }
    }

    /** a CR servo at the centre pulse stops; then its PWM off (never port 5) */
    private static void stopPort(ServoControllerEx sc, int port) {
        if (port == GATE_PORT) {
            return;
        }
        sc.setServoPosition(port, 0.5);
        sc.setServoPwmDisable(port);
    }

    private static int clampPort(int p) {
        return Math.max(0, Math.min(GATE_PORT - 1, p));
    }

    /** the SDK skips writes equal to the last one it sent (even after the hub turned the PWM off): forget them */
    private static void forgetCache(CRServo kicker, ServoController hub) {
        for (Object c : new Object[]{hub, kicker == null ? null : kicker.getController()}) {
            if (c instanceof LynxServoController) {
                ((LynxServoController) c).forgetLastKnown();
            }
        }
    }
}
