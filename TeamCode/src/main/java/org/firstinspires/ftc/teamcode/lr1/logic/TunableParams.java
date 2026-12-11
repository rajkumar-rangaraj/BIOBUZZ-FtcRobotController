package org.firstinspires.ftc.teamcode.lr1.logic;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * A short list of numbers the operator changes with the D-pad (no FTC Dashboard in this project):
 * UP / DOWN selects, LEFT / RIGHT changes by the step. A 0 / 1 parameter (step 1, range 0..1) is a switch.
 * Pure Java (unit tested).
 */
public class TunableParams {
    public static class Param {
        public final String name, format;
        public final double step, min, max;
        public double value;

        Param(String name, double value, double step, double min, double max, String format) {
            this.name = name;
            this.value = value;
            this.step = step;
            this.min = min;
            this.max = max;
            this.format = format;
        }

        boolean isSwitch() {
            return step == 1 && min == 0 && max == 1;
        }
    }

    private final List<Param> params = new ArrayList<>();
    private int sel = 0;
    private int version = 0;

    public TunableParams add(String name, double value, double step, double min, double max, String format) {
        params.add(new Param(name, value, step, min, max, format));
        return this;
    }

    public TunableParams addSwitch(String name, boolean on) {
        return add(name, on ? 1 : 0, 1, 0, 1, "%.0f");
    }

    public double get(String name) {
        for (Param p : params) {
            if (p.name.equals(name)) {
                return p.value;
            }
        }
        throw new IllegalArgumentException("no parameter " + name);
    }

    public boolean on(String name) {
        return get(name) >= 0.5;
    }

    public void set(String name, double v) {
        for (Param p : params) {
            if (p.name.equals(name)) {
                p.value = clip(p, v);
                version++;
                return;
            }
        }
        throw new IllegalArgumentException("no parameter " + name);
    }

    public void next() {
        sel = (sel + 1) % params.size();
    }

    public void prev() {
        sel = (sel + params.size() - 1) % params.size();
    }

    public void inc() {
        change(+1);
    }

    public void dec() {
        change(-1);
    }

    private void change(int dir) {
        Param p = params.get(sel);
        double v = p.value + dir * p.step;
        v = Math.round(v / p.step) * p.step;      // no 0.30000000004 on the screen
        p.value = clip(p, v);
        version++;
    }

    private static double clip(Param p, double v) {
        return Math.max(p.min, Math.min(p.max, v));
    }

    public String selectedName() {
        return params.get(sel).name;
    }

    /** changes each time a value changes (so an OpMode can copy values only when needed) */
    public int version() {
        return version;
    }

    public List<String> lines() {
        List<String> out = new ArrayList<>();
        for (int i = 0; i < params.size(); i++) {
            Param p = params.get(i);
            String v = p.isSwitch() ? (p.value >= 0.5 ? "ON" : "off") : String.format(Locale.US, p.format, p.value);
            out.add((i == sel ? ">> " : "   ") + p.name + " = " + v);
        }
        return out;
    }

    public String compact() {
        StringBuilder sb = new StringBuilder();
        for (Param p : params) {
            if (sb.length() > 0) {
                sb.append(' ');
            }
            sb.append(p.name).append('=').append(String.format(Locale.US, p.format, p.value));
        }
        return sb.toString();
    }
}
