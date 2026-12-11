package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.logic.FlywheelController;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.ReadyGate;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotAnalyzer;
import org.firstinspires.ftc.teamcode.lr1.logic.ShooterGuard;
import org.firstinspires.ftc.teamcode.lr1.logic.TunableParams;

/*
 * TEST_PLAN S-cal / S1 / S2 on the bench: shooter (6000 RPM, belt 1:1, 2 Hogbacks + 2 steel flywheels) on the printed
 * shooter side plates bolted to a board. Needs "shooter"; uses "kicker" (feed) and "blocker" if configured.
 *
 *   Y          flywheel ON / OFF                 X   next RPM preset (2442 .. 3400)
 *   RB (hold)  kicker feeds (only once READY if gate = ON; the blocker retracts first and waits 0.71 s)
 *   B          flywheel OFF now                  BACK  reset the shot statistics
 *   D-pad      rpm, controller (swCtl ON = our FlywheelController, OFF = the hub's velocity PIDF) and gains
 *
 * Protected like the match code: rpm capped at LR1Config.SHOOTER_MAX_RPM unless "allowHigh" is switched ON (then
 * <= 5800 for at most 20 s), ShooterGuard stops it when it gets power but does not turn, and the flywheel switches
 * itself off after 120 s ON (Y = on again).
 *
 * Every loop is logged (/sdcard/lr1/shooter_*.csv, typically 150-300 Hz); every shot is a row in shots_*.csv.
 */
@Disabled // 11 Dec OpMode cleanup: old shooter bench, superseded by the web shoot tests
@TeleOp(name = "LR1 S-cal Shooter Speed + Scatter", group = "LR1 Bench")
public class LR1BenchShooter extends LR1BenchBase {
    private static final double CLOSE_STILL_S = 0.30;

    private static double rpmToTps(double rpm) {
        return rpm * LR1Config.TICKS_6000 / 60.0;
    }

    private static double tpsToRpm(double tps) {
        return tps * 60.0 / LR1Config.TICKS_6000;
    }

    @Override
    protected void runBench() {
        if (!setUp("LR1 S-cal Shooter", LR1Config.SHOOTER)) {
            return;
        }
        DcMotorEx sh = hw.shooter;
        TunableParams p = new TunableParams()
                .add("rpm", 2700, 25, 500, LR1Config.SHOOTER_BENCH_ABS_MAX_RPM, "%.0f")
                .addSwitch("allowHigh", false)
                .addSwitch("swCtl", true)
                .add("kV_x1e4", 1e4 / 2800.0, 0.05, 1.0, 8.0, "%.2f")
                .add("kS", 0.02, 0.005, 0.0, 0.2, "%.3f")
                .add("kP_x1e3", 2.0, 0.25, 0.0, 30.0, "%.2f")
                .add("kI_x1e3", 2.0, 0.25, 0.0, 30.0, "%.2f")
                .add("hubP", 1.2, 0.1, 0.0, 50.0, "%.2f")
                .add("hubI", 0.12, 0.02, 0.0, 10.0, "%.2f")
                .add("hubD", 0.0, 0.1, 0.0, 10.0, "%.2f")
                .add("hubF", 32767.0 / 2800.0, 0.1, 0.0, 30.0, "%.2f")
                .add("kickPower", 1.0, 0.05, -1.0, 1.0, "%.2f")
                .addSwitch("gate", true)
                .add("dipStartPct", 3.0, 0.5, 1.0, 10.0, "%.1f")
                .add("readyTolPct", 1.0, 0.25, 0.25, 5.0, "%.2f");
        FlywheelController fc = new FlywheelController();
        ShooterGuard guard = new ShooterGuard();
        ReadyGate ready = new ReadyGate();
        ShotAnalyzer an = new ShotAnalyzer();
        CsvLog log = new CsvLog("shooter", "t", "targetRpm", "rpm", "ticks", "power", "volts", "ready", "kick", "inShot",
                "ctl");
        CsvLog shots = new CsvLog("shots", "n", "t", "targetRpm", "preRpm", "minRpm", "dipPct", "recoveryS",
                "energyFrac", "volts", "ctl", "params");
        showIntro("LR1 S-cal Shooter (S1 dip/recovery, S2 scatter)",
                "Y on/off  X preset  RB feed  B off  BACK reset   EYE PROTECTION, guards on,",
                "nobody in front of the hood exit. Clamp the board to the table.");

        boolean on = false, feeding = false, hubMode = false, readyOnce = false, closePending = false;
        double lastFeedT = -10;
        double onAt = 0, onSince = 0, spinUpS = Double.NaN, retractAt = -10, volts = hw.volts(), lastT = 0;
        String offReason = "";
        int loopN = 0, preset = 2, hubVersion = -1;
        double lastTarget = -1;
        if (hw.blocker != null) {
            hw.blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS);
        }

        while (opModeIsActive()) {
            hw.refresh();
            double t = clock.seconds(), dt = t - lastT;
            lastT = t;
            double vel = sh.getVelocity();
            int ticks = sh.getCurrentPosition();
            if (loopN++ % 10 == 0) {
                volts = hw.volts();
            }

            if (gamepad1.yWasPressed()) {
                on = !on;
                onAt = t;
                onSince = t;
                offReason = "";
                guard.reset();
                spinUpS = Double.NaN;
                readyOnce = false;
                fc.reset();
                ready.reset();
                if (hw.blocker != null) {
                    if (on) {
                        hw.blocker.setPosition(LR1Config.BLOCKER_RETRACT_POS);
                        closePending = false;
                    } else {
                        closePending = true;            // BLOCK only once the kicker is still (below)
                    }
                    retractAt = t;
                }
            }
            if (gamepad1.bWasPressed()) {
                on = false;
                closePending = hw.blocker != null;
            }
            if (gamepad1.xWasPressed()) {
                preset = (preset + 1) % LR1Config.SHOOTER_RPM_PRESETS.length;
                p.set("rpm", LR1Config.SHOOTER_RPM_PRESETS[preset]);
                ready.reset();
                readyOnce = false;
                onAt = t;
                spinUpS = Double.NaN;
            }
            if (gamepad1.backWasPressed()) {
                an.reset();
            }
            tune(p);
            fc.kV = p.get("kV_x1e4") / 1e4;
            fc.kS = p.get("kS");
            fc.kP = p.get("kP_x1e3") / 1e3;
            fc.kI = p.get("kI_x1e3") / 1e3;
            ready.tolFrac = p.get("readyTolPct") / 100.0;
            an.dipStartFrac = p.get("dipStartPct") / 100.0;

            double wantRpm = p.on("allowHigh") ? p.get("rpm") : Math.min(p.get("rpm"), LR1Config.SHOOTER_MAX_RPM);
            double maxOnS = wantRpm > LR1Config.SHOOTER_MAX_RPM ? LR1Config.BENCH_SHOOTER_HIGH_MAX_ON_S
                    : LR1Config.BENCH_SHOOTER_MAX_ON_S;
            boolean autoOff = false;
            if (on && t - onSince >= maxOnS) {
                autoOff = true;
                offReason = String.format("auto OFF after %.0f s ON (Y = on again)", maxOnS);
            }
            if (on && guard.faulted()) {
                autoOff = true;
                offReason = guard.reason() + " (Y = on again)";
            }
            if (autoOff) {
                on = false;                             // the kicker stops this loop (feeding needs on)
                closePending = hw.blocker != null;
            }
            double target = on ? rpmToTps(wantRpm) : 0;
            boolean wantHub = !p.on("swCtl");
            if (wantHub != hubMode) {
                hubMode = wantHub;
                sh.setMode(hubMode ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                fc.reset();
            }
            double power;
            if (hubMode) {
                // the hub's PIDF sets the power itself: assume it pushes hard whenever a speed is wanted
                guard.update(t, target > 0 ? 1.0 : 0.0, tpsToRpm(vel), tpsToRpm(target));
                double hubTarget = guard.faulted() ? 0 : target;
                if (p.version() != hubVersion || hubTarget != lastTarget) {
                    sh.setVelocityPIDFCoefficients(p.get("hubP"), p.get("hubI"), p.get("hubD"), p.get("hubF"));
                    sh.setVelocity(hubTarget);
                    hubVersion = p.version();
                    lastTarget = hubTarget;
                }
                power = Double.NaN;
            } else {
                hubVersion = -1;
                lastTarget = -1;
                power = guard.update(t, fc.update(dt, target, vel, volts), tpsToRpm(vel), tpsToRpm(target));
                sh.setPower(power);
            }
            boolean isReady = ready.update(t, vel, target);
            if (isReady && !readyOnce) {
                readyOnce = true;
                spinUpS = t - onAt;
            }

            boolean blockerOpen = hw.blocker == null || t - retractAt >= LR1Config.BLOCKER_DWELL_S;
            boolean rb = gamepad1.right_bumper;
            feeding = on && rb && blockerOpen && (feeding || isReady || !p.on("gate"));
            if (hw.kicker != null) {
                hw.kicker.setPower(feeding ? p.get("kickPower") : 0);
            }
            if (feeding) {
                lastFeedT = t;
            }

            ShotAnalyzer.Shot s = an.update(t, ticks, vel, target);
            if (s != null) {
                shots.row(s.index, s.t, tpsToRpm(s.target), tpsToRpm(s.preSpeed), tpsToRpm(s.minSpeed), s.dipPct,
                        s.recoveryS, s.energyFrac, volts, hubMode ? "hub" : "sw", p.compact());
                gamepad1.rumble(60);
            }
            log.row(t, tpsToRpm(target), tpsToRpm(vel), ticks, power, volts, isReady ? 1 : 0, feeding ? 1 : 0,
                    an.inShot() ? 1 : 0, hubMode ? "hub" : "sw");
            // close like BlockerSequence CLOSING: kicker stopped first, BLOCK after 0.30 s still and no shot running
            if (closePending && !feeding && t - lastFeedT >= CLOSE_STILL_S && !an.inShot()) {
                hw.blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS);
                closePending = false;
            }

            if (screenDue()) {
                telemetry.addData("Flywheel", "%s  %.0f / %.0f RPM  %s  %s", on ? "ON" : "off", tpsToRpm(vel),
                        wantRpm, isReady ? "READY" : "", hubMode ? "(hub PIDF)" : "(software FF+PI)");
                if (wantRpm < p.get("rpm")) {
                    telemetry.addLine(String.format("rpm capped at %.0f: set allowHigh ON for more (max %.0f s)",
                            LR1Config.SHOOTER_MAX_RPM, LR1Config.BENCH_SHOOTER_HIGH_MAX_ON_S));
                }
                if (on) {
                    telemetry.addData("Auto OFF in", "%.0f s", maxOnS - (t - onSince));
                } else if (!offReason.isEmpty()) {
                    telemetry.addLine("!! " + offReason);
                }
                telemetry.addData("Spin-up to ready", "%.2f s (sim 2.26 s to 3000 RPM)", spinUpS);
                telemetry.addData("Power / battery", "%.2f / %.2f V   loop %.0f Hz", power, volts, loopHz());
                int n = an.shots().size();
                telemetry.addData("Shots", "%d   dip mean %.1f %% max %.1f %%   recovery mean %.2f s max %.2f s", n,
                        an.dipStats().mean(), an.dipStats().max(), an.recoveryStats().mean(), an.recoveryStats().max());
                telemetry.addData("Contact speed sd", "%.2f %% (controller; own target <= 0.5 %%)",
                        an.preSpeedStats().cvPercent());
                telemetry.addData("Exit-speed proxy sd", "%.2f %% (target <= 3 %%, stretch 1.5 %%; video = real)",
                        an.exitSpeedProxySigmaPct());
                if (n >= 10) {
                    telemetry.addLine("S1 dip <= 8 %: " + passFail(an.dipStats().max() <= 8.0)
                            + "   recovery <= 0.20 s: " + passFail(an.recoveryStats().mean() <= 0.20));
                    double sig = an.exitSpeedProxySigmaPct();
                    telemetry.addLine("Scatter proxy: " + (sig <= 1.5 ? "PASS (stretch 1.5 %)" : sig <= 3.0 ? "PASS (3 %)"
                            : "FAIL (> 3 %)") + (n < 40 ? "  - S2 needs 40 shots" : ""));
                }
                showParams(p);
                telemetry.addData("Log", log.status());
                telemetry.update();
            }
        }
        sh.setPower(0);
        if (hw.kicker != null) {
            hw.kicker.setPower(0);
        }
        if (hw.blocker != null) {
            hw.blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS);
        }
        log.close();
        shots.close();
    }
}
