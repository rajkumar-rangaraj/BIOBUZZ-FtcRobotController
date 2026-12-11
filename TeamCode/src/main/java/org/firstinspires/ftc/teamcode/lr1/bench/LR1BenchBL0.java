package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.TunableParams;

import java.util.Locale;

/*
 * TEST_PLAN BL0 (b): back-drive torque of the UNPOWERED 25-2 blocker servo (not published; the fail-safe needs
 * <= 0.06 N m). Servo on the LRB2 stand, LRB2 arm on the servo hub, string + luggage scale at r 27.3 mm.
 * For each crank angle 15 / 60 / 90 / 150 deg: the servo drives the arm there, then its PWM goes OFF (limp, like a
 * robot that is switched off); angles count from zeroPos (default: the UNLOCK end = servo 0 deg on the v12.1 drop
 * gate, LOCK is at 85 since 10 Dec - was 65); pull slowly at 90 deg to the arm, read the PEAK when the arm starts to turn,
 * dial the reading in with D-pad LEFT / RIGHT ("kg") and press A. 3 pulls per angle, Y = next angle.
 * Needs "blocker" (any servo port works on the bench).
 *
 *   A  record this pull     B  re-position (PWM on, back to the angle, PWM off)     Y  next angle
 *   D-pad  kg reading / zeroPos (servo position at crank 0 deg) / dir / radius
 */
@Disabled // 11 Dec OpMode cleanup: old blocker crank bench, done (v12.1 drop gate now)
@TeleOp(name = "LR1 BL0 Blocker Back-drive Torque", group = "LR1 Bench")
public class LR1BenchBL0 extends LR1BenchBase {

    private static final double[] ANGLES = {15, 60, 90, 150};

    @Override
    protected void runBench() {
        if (!setUp("LR1 BL0 Back-drive", LR1Config.BLOCKER)) {
            return;
        }
        TunableParams p = new TunableParams()
                .add("kg", 0.0, 0.01, 0.0, 5.0, "%.2f")
                // protractor 0 = servo position at the UNLOCK end (v12.1: servo 0 deg = axle fully out; v17: crank 0)
                .add("zeroPos", LR1Config.BLOCKER_V17 ? LR1Config.BLOCKER_V17_POS_AT_0_DEG
                        : Math.min(LR1Config.BLOCKER_BLOCK_POS, LR1Config.BLOCKER_RETRACT_POS), 0.005, 0.0, 1.0, "%.3f")
                .addSwitch("dirPlus", true)
                .add("radiusMm", 27.3, 0.1, 5.0, 100.0, "%.1f");
        CsvLog log = new CsvLog("bl0backdrive", "t", "angleDeg", "pull", "kg", "radiusMm", "torqueNm", "servoPos");
        showIntro("LR1 BL0 blocker back-drive torque",
                "Set zeroPos so the arm points at 0 on the protractor, then pull at r 27.3 mm.",
                "A record pull, B re-position, Y next angle.");

        double[] maxNm = new double[ANGLES.length];
        int[] pulls = new int[ANGLES.length];
        int idx = 0;
        double posCmd = position(p, ANGLES[0]);
        place(posCmd);
        int lastVersion = p.version();

        while (opModeIsActive()) {
            if (tune(p) && !p.selectedName().equals("kg") && !p.selectedName().equals("radiusMm")
                    && p.version() != lastVersion) {
                posCmd = position(p, ANGLES[idx]);
                place(posCmd);
            }
            lastVersion = p.version();
            if (gamepad1.bWasPressed()) {
                posCmd = position(p, ANGLES[idx]);
                place(posCmd);
            }
            if (gamepad1.yWasPressed()) {
                idx = (idx + 1) % ANGLES.length;
                posCmd = position(p, ANGLES[idx]);
                place(posCmd);
            }
            if (gamepad1.aWasPressed()) {
                double nm = p.get("kg") * 9.81 * p.get("radiusMm") / 1000.0;
                pulls[idx]++;
                maxNm[idx] = Math.max(maxNm[idx], nm);
                log.row(clock.seconds(), ANGLES[idx], pulls[idx], p.get("kg"), p.get("radiusMm"), nm, posCmd);
                gamepad1.rumble(150);
            }
            if (screenDue()) {
                telemetry.addLine(String.format(Locale.US, "CRANK %.0f deg   servo %.3f   %s", ANGLES[idx], posCmd,
                        LR1Hardware.pwmState(hw.blocker)));
                telemetry.addLine("Pull slowly at 90 deg to the arm; read the PEAK as it starts to turn.");
                boolean all = true, pass = true;
                for (int i = 0; i < ANGLES.length; i++) {
                    telemetry.addLine(String.format(Locale.US, "  %3.0f deg: %d pulls, max %.3f N m %s", ANGLES[i],
                            pulls[i], maxNm[i], pulls[i] == 0 ? "" : maxNm[i] <= LR1Config.BLOCKER_BACKDRIVE_MAX_NM ? "ok" : "HIGH"));
                    all &= pulls[i] >= 3;
                    pass &= maxNm[i] <= LR1Config.BLOCKER_BACKDRIVE_MAX_NM;
                }
                if (all) {
                    telemetry.addLine(pass ? "BL0 PASS: <= 0.06 N m - the springs alone return the pin to BLOCK"
                            : "BL0 FAIL: > 0.06 N m - fail-safe is SOFTWARE ONLY: write it in REVIEWS");
                } else {
                    telemetry.addLine("3 pulls at each angle needed");
                }
                showParams(p);
                telemetry.addData("Log", log.status());
                telemetry.update();
            }
            sleep(10);
        }
        log.close();
    }

    private static double position(TunableParams p, double crankDeg) {
        double d = (p.on("dirPlus") ? 1 : -1) * crankDeg / LR1Config.SERVO_RANGE_DEG;
        return Range.clip(p.get("zeroPos") + d, 0, 1);
    }

    /** PWM on, go to the angle, wait 1 s, PWM off (limp) */
    private void place(double pos) {
        LR1Hardware.pwm(hw.blocker, true);
        hw.blocker.setPosition(pos);
        pause(1.0, "Moving the arm ...");
        LR1Hardware.pwm(hw.blocker, false);
    }
}
