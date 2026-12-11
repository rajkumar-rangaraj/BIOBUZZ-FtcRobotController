package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

import java.util.ArrayList;
import java.util.List;

/*
 * SOFTWARE_PLAN v10.1 / TEST_PLAN C3b + E3: PWM OFF for ONE servo only - ((ServoImplEx) s).setPwmDisable(), never
 * getController().pwmDisable() (that switches off every servo of the hub, the kicker too).
 * Kicker runs slowly, scoop and blocker hold; then each servo in turn is switched off and back on. The software
 * reads isPwmEnabled() of all three; you confirm with your hands what really happened.
 * Bench: put at least 2 of kicker / scoop / blocker on the SAME hub (e.g. CH s0, s2, s4) - that is the hard case.
 * The scoop only takes part with the LB + RB + A chord, asked again before every scoop move (start, re-enable); at the
 * end its PWM is switched OFF.
 */
@Disabled // 11 Dec OpMode cleanup: servo PWM test done (forgetLastKnown fix is global)
@TeleOp(name = "LR1 Servo PWM-off Test (per servo)", group = "LR1 Bench")
public class LR1BenchServoPwm extends LR1BenchBase {

    private final List<String> results = new ArrayList<>();
    private int failures = 0;
    private CsvLog log;
    /** hw.scoop only after the LB + RB + A chord: the scoop swings to 0.5 (mid) - hands clear */
    private Servo scoop;

    @Override
    protected void runBench() {
        if (!setUp("LR1 Servo PWM test")) {
            return;
        }
        log = new CsvLog("servopwm", "t", "result", "detail");
        showIntro("LR1 Servo PWM-off test",
                "Kicker turns slowly; scoop + blocker hold. Keep fingers away from gears.",
                "Configured servos: kicker " + (hw.kicker != null) + ", scoop " + (hw.scoop != null)
                        + ", blocker " + (hw.blocker != null));
        scoop = hw.scoop != null && scoopChord() ? hw.scoop : null;
        int present = (hw.kicker != null ? 1 : 0) + (scoop != null ? 1 : 0) + (hw.blocker != null ? 1 : 0);
        if (present < 2) {
            while (opModeIsActive()) {
                telemetry.addLine("Need at least 2 of kicker / scoop / blocker configured.");
                telemetry.update();
                sleep(100);
            }
            return;
        }
        allOn();
        record(ask("All servos ON: kicker turning slowly, scoop + blocker STIFF (try to turn them gently)?"),
                "all servos powered", "a servo is not powered at the start: check the port / config type");

        if (hw.blocker != null) {
            offTest("blocker", hw.blocker);
        }
        if (scoop != null) {
            offTest("scoop", scoop);
        }
        if (hw.kicker != null) {
            LR1Hardware.pwm(hw.kicker, false);
            sleep(300);
            checkStates("kicker");
            record(ask("Kicker PWM OFF: kicker STOPPED, scoop + blocker still STIFF?"), "kicker off alone",
                    "kicker PWM off changed another servo");
            LR1Hardware.pwm(hw.kicker, true);
            hw.kicker.setPower(0.3);
        }
        hw.stopAll();
        LR1Hardware.pwm(scoop, false);                     // the scoop must not keep pushing after the test
        log.row(clock.seconds(), "SUMMARY", failures == 0 ? "ALL PASS" : failures + " FAIL");
        log.close();
        while (opModeIsActive()) {
            telemetry.addLine(failures == 0 ? "PWM TEST: ALL PASS" : "PWM TEST: " + failures + " FAIL");
            for (String r : results) {
                telemetry.addLine(r);
            }
            telemetry.update();
            sleep(50);
        }
    }

    private void allOn() {
        if (scoop != null && !scoopChord()) {
            hw.servoOff(scoop);                            // declined: leave the scoop out (limp) from here on
            scoop = null;
        }
        LR1Hardware.pwm(hw.kicker, true);
        LR1Hardware.pwm(hw.blocker, true);
        if (hw.kicker != null) {
            hw.kicker.setPower(0.3);
        }
        hw.servoTo(scoop, 0.5);
        if (hw.blocker != null) {
            hw.blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS);
        }
        // the chord must stay held for the whole scoop move: let go = scoop PWM off, scoop left out
        long end = System.nanoTime() + 800_000_000L;
        while (opModeIsActive() && System.nanoTime() < end) {
            if (scoop != null && !chord()) {
                hw.servoOff(scoop);
                scoop = null;
                results.add("NOTE scoop left out: chord released during its move");
            }
            telemetry.addLine(scoop != null ? "Scoop moving: KEEP HOLDING LB + RB + A" : "Servos moving...");
            telemetry.update();
            sleep(20);
        }
    }

    private boolean chord() {
        return gamepad1.left_bumper && gamepad1.right_bumper && gamepad1.a;
    }

    /** waits for LB + RB + A held (true) or B (false) - asked right before every scoop move */
    private boolean scoopChord() {
        gamepad1.bWasPressed();
        while (opModeIsActive()) {
            if (gamepad1.bWasPressed()) {
                return false;
            }
            if (gamepad1.left_bumper && gamepad1.right_bumper && gamepad1.a) {
                return true;
            }
            telemetry.addLine("The SCOOP moves to 0.5 (mid swing) now - hands clear.");
            telemetry.addLine("GO = HOLD LB + RB + A      leave the scoop out = B");
            telemetry.update();
            sleep(20);
        }
        return false;
    }

    private void offTest(String name, Object servo) {
        LR1Hardware.pwm(servo, false);
        sleep(300);
        checkStates(name);
        String others = (hw.kicker != null && !name.equals("kicker") ? "kicker STILL turning, " : "")
                + (scoop != null && !name.equals("scoop") ? "scoop STILL stiff, " : "")
                + (hw.blocker != null && !name.equals("blocker") ? "blocker STILL stiff" : "");
        record(ask(name.toUpperCase() + " PWM OFF: " + name + " is LIMP (turns by hand)?", "AND " + others + "?"),
                name + " off alone, others unaffected", name + " PWM off: wrong servo went limp (or none)");
        if (servo != scoop) {
            LR1Hardware.pwm(servo, true);
        }
        allOn();                                           // the scoop comes back on only with the chord
        record(ask(name + " PWM back ON: " + name + " stiff again at its position?"), name + " re-enabled",
                name + " did not come back after setPwmEnable()");
    }

    /** the software's own view: only the named servo may report PWM OFF */
    private void checkStates(String offName) {
        boolean ok = true;
        StringBuilder sb = new StringBuilder();
        Object[] servos = {hw.kicker, scoop, hw.blocker};
        String[] names = {LR1Config.KICKER, LR1Config.SCOOP, LR1Config.BLOCKER};
        for (int i = 0; i < 3; i++) {
            if (servos[i] == null) {
                continue;
            }
            String st = LR1Hardware.pwmState(servos[i]);
            boolean shouldBeOff = names[i].equals(offName);
            ok &= shouldBeOff == st.equals("PWM OFF");
            sb.append(names[i]).append(": ").append(st).append("  ");
        }
        record(ok, "isPwmEnabled after " + offName + " off: " + sb, "isPwmEnabled WRONG after " + offName + " off: " + sb);
    }

    private void record(boolean ok, String passText, String failText) {
        String r = (ok ? "PASS " : "FAIL ") + (ok ? passText : failText);
        results.add(r);
        log.row(clock.seconds(), ok ? "PASS" : "FAIL", ok ? passText : failText);
        if (!ok) {
            failures++;
        }
    }
}
