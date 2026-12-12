package org.firstinspires.ftc.teamcode.lr1.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.logic.CheckResult;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Turret;

import java.util.List;

/*
 * LR1 automatic self-check: runs every component check once, in a row (README_LR1.md "LR1 Auto Check").
 * Before it starts it asks: robot on blocks? (else the drive checks are skipped), turret on its alignment mark?
 * (else the turret is skipped). Right before the scoop it asks for the LB + RB + A chord, which must stay held for the
 * whole swing (release = scoop stops, PWM off). Unplugged devices are skipped (SKIP).
 * B aborts the running check (motors 0, kicker 0, blocker BLOCK, scoop PWM off). At the end: PASS / WARN / FAIL / SKIP
 * table on the screen and in /sdcard/lr1/autocheck_*.csv.
 */
@TeleOp(name = "LR1 Auto Check", group = "LR1 Test")
public class LR1AutoCheck extends LR1CheckBase {

    @Override
    protected void runBench() {
        setUp("LR1 Auto Check");
        Turret turret = new Turret(hw.turret);
        List<ComponentCheck> list = Checks.all(hw, turret);
        CsvLog log = newLog("autocheck");
        showIntro("LR1 AUTO CHECK - every component briefly, PASS/FAIL table at the end",
                "No balls in the robot. Press PLAY, then answer the questions.");
        if (!opModeIsActive()) {
            return;
        }

        boolean onBlocks = ask("Is the robot ON BLOCKS with all 4 wheels free?",
                "NO = the drive checks are skipped.");
        if (turret.present()) {
            if (ask("Is the turret ON its alignment mark (turned there by hand)?",
                    "YES = zero it there (0 deg, shooter over the intake) and test it, NO = skip the turret.")) {
                turret.zeroOnMark(hw::refresh);
            }
        }

        for (int i = 0; i < list.size() && opModeIsActive(); i++) {
            ComponentCheck c = list.get(i);
            String why = c.missing();
            if (why == null && c.needs() == ComponentCheck.Needs.ON_BLOCKS && !onBlocks) {
                why = "robot not on blocks";
            }
            if (why == null && c.needs() == ComponentCheck.Needs.TURRET_ZERO && !turret.zeroed()) {
                why = "turret not zeroed on the mark";
            }
            if (why == null && c.needs() == ComponentCheck.Needs.CHORD && !waitForChord(c.title)) {
                why = c.title + " not confirmed (LB + RB + A)";
            }
            if (why != null) {
                c.setResult(CheckResult.skip("%s", why));
            } else {
                run(c, list, i);
                if (c.needsConfirm() && c.result() != null && c.result().confirmable() && opModeIsActive()) {
                    String detail = c.result().detail;
                    c.setResult(ask("Did the " + c.title + " move correctly?", detail)
                            ? CheckResult.pass("seen moving right (%s)", detail)
                            : CheckResult.fail("seen moving WRONG: direction / positions / linkage"));
                }
            }
            logResult(log, c);
        }
        hw.stopAll();
        log.close();
        while (opModeIsActive()) {
            telemetry.addLine("LR1 AUTO CHECK DONE");
            showTable(list, -1);
            telemetry.addData("Log", log.status());
            telemetry.update();
            sleep(100);
        }
    }

    private void run(ComponentCheck c, List<ComponentCheck> list, int index) {
        gamepad1.bWasPressed();
        c.setChordHeld(chordHeld());
        c.start(clock.seconds());
        while (opModeIsActive()) {
            hw.refresh();
            c.setChordHeld(chordHeld());
            if (gamepad1.bWasPressed()) {
                c.stop();
                hw.stopAll();
                c.setResult(CheckResult.skip("aborted with B"));
                return;
            }
            if (c.update(clock.seconds())) {
                break;
            }
            if (screenDue()) {
                telemetry.addLine(String.format("AUTO CHECK %d / %d", index + 1, list.size()));
                showCheck(c, true);
                telemetry.addLine("");
                showTable(list, index);
                telemetry.update();
            }
        }
        c.stop();
        if (c.result() == null) {
            c.setResult(CheckResult.skip("stopped"));
        }
    }

    /**
     * Asked right before the swing (not once at the start): waits until LB + RB + A are all held -> true (the check then
     * needs them held for the whole swing); B -> false (skip).
     */
    private boolean waitForChord(String what) {
        gamepad1.bWasPressed();
        while (opModeIsActive()) {
            if (gamepad1.bWasPressed()) {
                return false;
            }
            if (chordHeld()) {
                return true;
            }
            telemetry.addLine("Next: " + what + " - it swings 170 deg. Hands clear.");
            telemetry.addLine("RUN = HOLD LB + RB + A (keep holding until it is done)      SKIP = B");
            telemetry.update();
            sleep(20);
        }
        return false;
    }
}
