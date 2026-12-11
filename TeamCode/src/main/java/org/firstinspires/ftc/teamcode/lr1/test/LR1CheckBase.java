package org.firstinspires.ftc.teamcode.lr1.test;

import org.firstinspires.ftc.teamcode.lr1.bench.LR1BenchBase;
import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.logic.CheckResult;

import java.util.List;
import java.util.Locale;

/** Screen + CSV plumbing shared by LR1ComponentTest and LR1AutoCheck (on top of the bench base). */
public abstract class LR1CheckBase extends LR1BenchBase {

    protected CsvLog newLog(String name) {
        return new CsvLog(name, "t", "component", "configNames", "plannedPort", "configuredAt", "verdict", "detail",
                "volts");
    }

    protected void logResult(CsvLog log, ComponentCheck c) {
        CheckResult r = c.result();
        log.row(clock.seconds(), c.title, String.join(" ", c.configNames), c.port(), c.configuredAt(),
                r == null ? "NOT RUN" : r.verdict.toString(), r == null ? "" : r.detail, hw.volts());
    }

    /** the selected / running check: names, ports, what + means, live values, result */
    protected void showCheck(ComponentCheck c, boolean running) {
        telemetry.addLine(String.format(Locale.US, "== %s ==  %s", c.title, running ? "RUNNING (B = stop)" : ""));
        if (c.configNames.length > 0) {
            telemetry.addData("Config name / port", c.port());
            telemetry.addData("Configured at", c.configuredAt());
        }
        telemetry.addData("Expected", c.expected());
        if (running) {
            telemetry.addData("Step", c.status());
        }
        for (String l : c.live()) {
            telemetry.addLine("  " + l);
        }
        telemetry.addData("Result", c.verdictText());
    }

    /** one line per check: verdict + title */
    protected void showTable(List<ComponentCheck> list, int selected) {
        int pass = 0, fail = 0, warn = 0, skip = 0, open = 0;
        for (int i = 0; i < list.size(); i++) {
            ComponentCheck c = list.get(i);
            CheckResult r = c.result();
            String v = r == null ? "  -  " : r.verdict.toString();
            telemetry.addLine(String.format(Locale.US, "%s%-4s %s", i == selected ? "> " : "  ", v, c.title));
            if (r == null) {
                open++;
            } else {
                switch (r.verdict) {
                    case PASS: pass++; break;
                    case FAIL: fail++; break;
                    case WARN: warn++; break;
                    default: skip++; break;
                }
            }
        }
        telemetry.addLine(String.format(Locale.US, "PASS %d  WARN %d  FAIL %d  SKIP %d  not run %d   battery %.2f V",
                pass, warn, fail, skip, open, hw.volts()));
    }

    /** the scoop chord: LB + RB + A all held right now (checked before AND during the scoop swing) */
    protected boolean chordHeld() {
        return gamepad1.left_bumper && gamepad1.right_bumper && gamepad1.a;
    }
}
