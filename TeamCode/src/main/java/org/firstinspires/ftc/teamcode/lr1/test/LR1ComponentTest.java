package org.firstinspires.ftc.teamcode.lr1.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.logic.CheckResult;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Turret;

import java.util.List;

/*
 * LR1 component test: one menu for every part of the robot (README_LR1.md "LR1 Component Test").
 *
 *   D-pad UP / DOWN   select a component (only while nothing runs)
 *   A                 run the selected check (power-limited, timed, MotorProtection current cut-off)
 *   B                 stop at once: the running check's motors 0, kicker 0, blocker to BLOCK, scoop PWM OFF (limp
 *                     where it is - it does not return), then every motor 0
 *   X                 turret: ZERO here - turn the turret by hand onto the alignment mark first (= 0 deg, shooter over the intake)
 *   LB + RB + A       scoop only: the confirmation chord, HELD for the whole swing (release = scoop stops, PWM off)
 *   Y / RB            servos and kicker have no sensor: after a run, Y = I saw it move right (PASS),
 *                     RB = it did not (FAIL)
 * Drive checks ask once "robot on blocks?". Every result also goes to /sdcard/lr1/componenttest_*.csv.
 */
@TeleOp(name = "LR1 Component Test", group = "LR1 Test")
public class LR1ComponentTest extends LR1CheckBase {

    @Override
    protected void runBench() {
        setUp("LR1 Component Test");
        Turret turret = new Turret(hw.turret);
        List<ComponentCheck> list = Checks.all(hw, turret);
        CsvLog log = newLog("componenttest");
        showIntro("LR1 COMPONENT TEST", "D-pad = select, A = run, B = stop, X = zero turret on the mark",
                "Scoop: hold LB + RB and press A");

        int sel = 0;
        boolean onBlocks = false;
        ComponentCheck running = null;
        String msg = "";
        while (opModeIsActive()) {
            hw.refresh();
            double t = clock.seconds();
            ComponentCheck c = list.get(sel);
            if (running != null) {
                running.setChordHeld(chordHeld());
                if (gamepad1.bWasPressed()) {
                    running.stop();
                    hw.stopAll();
                    running.setResult(CheckResult.skip("stopped with B"));
                    logResult(log, running);
                    running = null;
                } else if (running.update(t)) {
                    running.stop();
                    logResult(log, running);
                    msg = running.needsConfirm() && running.result().confirmable()
                            ? "Did it move right? Y = yes (PASS), RB = no (FAIL)" : "";
                    running = null;
                }
            } else {
                if (gamepad1.dpadDownWasPressed()) {
                    sel = (sel + 1) % list.size();
                    msg = "";
                }
                if (gamepad1.dpadUpWasPressed()) {
                    sel = (sel + list.size() - 1) % list.size();
                    msg = "";
                }
                c = list.get(sel);
                if (gamepad1.bWasPressed()) {
                    hw.stopAll();
                }
                if (gamepad1.xWasPressed() && turret.present()) {
                    turret.zeroOnMark(hw::refresh);
                    msg = "Turret zeroed: now = 0 deg (alignment mark, shooter over the intake)";
                    gamepad1.rumble(200);
                }
                if (c.needsConfirm() && c.result() != null && c.result().confirmable()) {
                    if (gamepad1.yWasPressed()) {
                        c.setResult(CheckResult.pass("seen moving right (%s)", c.result().detail));
                        logResult(log, c);
                        msg = "";
                    } else if (gamepad1.rightBumperWasPressed() && !gamepad1.left_bumper) {
                        c.setResult(CheckResult.fail("seen moving WRONG: direction / positions / linkage"));
                        logResult(log, c);
                        msg = "";
                    }
                }
                if (gamepad1.aWasPressed()) {
                    String why = c.missing();
                    if (why != null) {
                        c.setResult(CheckResult.skip("%s", why));
                        msg = why;
                    } else if (c.needs() == ComponentCheck.Needs.ON_BLOCKS && !onBlocks) {
                        onBlocks = ask("Is the robot ON BLOCKS with all 4 wheels free?",
                                "The wheels will spin at " + (int) (100 * org.firstinspires.ftc.teamcode.lr1.hw.LR1Config
                                        .TEST_DRIVE_POWER) + " % power.");
                        msg = onBlocks ? "Blocks confirmed: press A again" : "Put the robot on blocks first";
                    } else if (c.needs() == ComponentCheck.Needs.TURRET_ZERO && !turret.zeroed()) {
                        msg = "Turn the turret by hand onto the alignment mark, then press X to zero it";
                    } else if (c.needs() == ComponentCheck.Needs.CHORD && !chordHeld()) {
                        msg = "Scoop: hands clear, then HOLD LB + RB and press A - keep all three held during the swing";
                    } else {
                        msg = c.needs() == ComponentCheck.Needs.CHORD
                                ? "Scoop swinging: KEEP HOLDING LB + RB + A (release = stop)" : "";
                        running = c;
                        c.setChordHeld(chordHeld());
                        c.start(t);
                    }
                }
            }
            if (screenDue()) {
                showCheck(running != null ? running : c, running != null);
                if (!msg.isEmpty()) {
                    telemetry.addLine(">> " + msg);
                }
                telemetry.addLine("");
                showTable(list, sel);
                telemetry.addData("Log", log.status());
                telemetry.update();
            }
        }
        if (running != null) {
            running.stop();
        }
        hw.stopAll();
        log.close();
    }
}
