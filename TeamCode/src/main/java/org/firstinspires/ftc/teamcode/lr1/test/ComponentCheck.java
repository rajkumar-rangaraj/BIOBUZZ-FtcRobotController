package org.firstinspires.ftc.teamcode.lr1.test;

import com.qualcomm.robotcore.hardware.HardwareDevice;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.logic.CheckResult;

import java.util.ArrayList;
import java.util.List;

/**
 * One component check, shared by LR1ComponentTest (menu, A = run) and LR1AutoCheck (runs them all in a row).
 * Life cycle: {@link #start} once, {@link #update} every loop until it returns true (then {@link #result()} is set),
 * {@link #stop} at the end or when B aborts. Every check is power-limited and timed; it always ends.
 */
public abstract class ComponentCheck {
    /** extra conditions before a check may run */
    public enum Needs { NOTHING, ON_BLOCKS, TURRET_ZERO, CHORD }

    public final String title;
    /** config name(s) shown on the screen; the first one is the device looked up for "configured at" */
    public final String[] configNames;
    protected final LR1Hardware hw;
    protected CheckResult result;
    protected String status = "";
    protected double t0;
    /** the OpMode sets this every loop: LB + RB + A held right now (checks with {@link Needs#CHORD} need it held) */
    protected boolean chordHeld = false;

    protected ComponentCheck(LR1Hardware hw, String title, String... configNames) {
        this.hw = hw;
        this.title = title;
        this.configNames = configNames;
    }

    /** null = can run; else why it is skipped (device not configured) */
    public String missing() {
        List<String> miss = new ArrayList<>();
        for (String n : configNames) {
            if (hw.missing.contains(n)) {
                miss.add(n);
            }
        }
        return miss.isEmpty() ? null : "not configured: " + String.join(", ", miss);
    }

    public Needs needs() {
        return Needs.NOTHING;
    }

    public void setChordHeld(boolean held) {
        chordHeld = held;
    }

    /** true = no sensor can judge it: a person must confirm what it did (LR1ComponentTest Y / RB, LR1AutoCheck A / B) */
    public boolean needsConfirm() {
        return false;
    }

    public void start(double t) {
        t0 = t;
        result = null;
        status = "running";
    }

    /** @return true when finished ({@link #result} set) */
    public abstract boolean update(double t);

    /** power off everything this check drives (B, abort, end): motors 0, blocker to BLOCK, scoop PWM off */
    public abstract void stop();

    /** live values for the screen (called ~10 x per second, may read currents) */
    public List<String> live() {
        return new ArrayList<>();
    }

    public CheckResult result() {
        return result;
    }

    public void setResult(CheckResult r) {
        result = r;
    }

    public String status() {
        return status;
    }

    public String port() {
        StringBuilder sb = new StringBuilder();
        for (String n : configNames) {
            sb.append(sb.length() == 0 ? "" : ", ").append(n).append("=").append(LR1Config.plannedPort(n));
        }
        return sb.toString();
    }

    public String configuredAt() {
        StringBuilder sb = new StringBuilder();
        for (String n : configNames) {
            HardwareDevice d = hw.deviceByName(n);
            sb.append(sb.length() == 0 ? "" : ", ").append(LR1Hardware.where(d));
        }
        return sb.toString();
    }

    public String expected() {
        return configNames.length == 0 ? "" : LR1Config.expectedPlus(configNames[0]);
    }

    public String verdictText() {
        return result == null ? "not run" : result.toString();
    }
}
