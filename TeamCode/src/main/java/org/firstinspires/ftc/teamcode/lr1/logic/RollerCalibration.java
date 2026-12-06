package org.firstinspires.ftc.teamcode.lr1.logic;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Collection;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Review rounds 20 / 21: the KNOWN-CLEAR pit calibration of the intake rollers - the only anchor that lets the driver
 * map believe "no ball in the rollers". Measured by the bench OpMode "LR1 Roller Calibrate (rollers EMPTY)" with the
 * rollers checked empty by the coach: per power the settled free-running current and speed, the dead time (power on
 * -> turning), the spin-up time constant after it and the spin-up current per unit of speed deficit. Saved as
 * roller_cal.json in the LR1 log folder (CsvLog.dir(): AppUtil.ROOT_FOLDER/lr1 = /storage/emulated/0/lr1, which
 * /sdcard/lr1 points to), loaded by the TeleOp at INIT. Pure Java (parse / validate / measure are unit tested).
 */
public final class RollerCalibration {
    public static final String FILE_NAME = "roller_cal.json";

    /**
     * one power: free current (A), free speed (ticks/s, signed: positive = turning IN with positive power), spin-up
     * current per unit deficit (A), spin-up time constant after the dead time (s), dead time (s), the highest current
     * actually READ during the run (A, finite) and whether the MotorGuard tapered during the run (round 23: its own
     * field - a taper never makes a value non-finite)
     */
    public static final class Entry {
        public final double power, amps, vel, spinK, tauS, deadS, peakA;
        public final boolean tapered;

        public Entry(double power, double amps, double vel, double spinK, double tauS, double deadS, double peakA,
                     boolean tapered) {
            this.power = power;
            this.amps = amps;
            this.vel = vel;
            this.spinK = spinK;
            this.tauS = tauS;
            this.deadS = deadS;
            this.peakA = peakA;
            this.tapered = tapered;
        }
    }

    private static final String[] FIELDS = {"power", "amps", "vel", "spinK", "tauS", "deadS", "peakA", "tapered"};
    private final TreeMap<Integer, Entry> entries = new TreeMap<>();
    public final long timestampMs;

    public RollerCalibration(long timestampMs, Collection<Entry> list) {
        this.timestampMs = timestampMs;
        for (Entry e : list) {
            entries.put(key(e.power), e);
        }
    }

    public static int key(double power) {
        return (int) Math.round(power * 20);
    }

    public Entry get(double power) {
        return entries.get(key(power));
    }

    public Collection<Entry> entries() {
        return entries.values();
    }

    public String toJson() {
        StringBuilder b = new StringBuilder();
        b.append("{\"timestampMs\": ").append(timestampMs).append(", \"entries\": [");
        boolean first = true;
        for (Entry e : entries.values()) {
            b.append(first ? "" : ", ").append(String.format(Locale.US,
                    "{\"power\": %.3f, \"amps\": %.4f, \"vel\": %.2f, \"spinK\": %.4f, \"tauS\": %.4f, "
                            + "\"deadS\": %.4f, \"peakA\": %.4f, \"tapered\": %d}",
                    e.power, e.amps, e.vel, e.spinK, e.tauS, e.deadS, e.peakA, e.tapered ? 1 : 0));
            first = false;
        }
        return b.append("]}").toString();
    }

    /** parses {@link #toJson()} output strictly (well-formed JSON, every field a number); IllegalArgumentException else */
    public static RollerCalibration parse(String json) {
        if (json == null) {
            throw new IllegalArgumentException("empty");
        }
        Object root = new Json(json).document();
        if (!(root instanceof Map)) {
            throw new IllegalArgumentException("not an object");
        }
        Map<?, ?> m = (Map<?, ?>) root;
        Object ts = m.get("timestampMs"), list = m.get("entries");
        if (!(ts instanceof Double) || !(list instanceof List) || ((List<?>) list).isEmpty()) {
            throw new IllegalArgumentException("timestampMs / entries missing");
        }
        List<Entry> out = new ArrayList<>();
        for (Object o : (List<?>) list) {
            if (!(o instanceof Map)) {
                throw new IllegalArgumentException("entry not an object");
            }
            double[] f = new double[FIELDS.length];
            for (int i = 0; i < FIELDS.length; i++) {
                Object v = ((Map<?, ?>) o).get(FIELDS[i]);
                if (!(v instanceof Double)) {
                    throw new IllegalArgumentException("entry without " + FIELDS[i]);
                }
                f[i] = (Double) v;
            }
            if (f[7] != 0 && f[7] != 1) {
                throw new IllegalArgumentException("tapered must be 0 or 1");
            }
            out.add(new Entry(f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7] == 1));
        }
        return new RollerCalibration((long) (double) (Double) ts, out);
    }

    /** null = no file; throws IOException / IllegalArgumentException on an unreadable one */
    public static RollerCalibration load(File f) throws IOException {
        if (f == null || !f.isFile()) {
            return null;
        }
        // java.io (not java.nio.file: the Control Hub's Android API level)
        try (InputStream in = new FileInputStream(f)) {
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            byte[] buf = new byte[4096];
            int n;
            while ((n = in.read(buf)) > 0) {
                out.write(buf, 0, n);
            }
            return parse(new String(out.toByteArray(), StandardCharsets.UTF_8));
        }
    }

    /** renames from -> to, replacing to (POSIX rename(2) on the hub: atomic) */
    public interface Renamer {
        boolean rename(File from, File to);
    }

    /**
     * atomic: written + synced to a temp file next to it, then renamed over the old one (on the hub - Linux - the
     * rename replaces it atomically). A failed rename fails the save: the old file is never deleted (round 22)
     */
    public void save(File f, java.util.function.Function<RollerCalibration, String> validator) throws IOException {
        save(f, validator, File::renameTo);
    }

    /**
     * Round 23 backstop: BEFORE anything is written, the JSON must parse back to the same calibration and that must
     * pass the validator (the TeleOp's own check) - a file the TeleOp would refuse never replaces a good one.
     */
    public void save(File f, java.util.function.Function<RollerCalibration, String> validator, Renamer renamer)
            throws IOException {
        String json = toJson();
        RollerCalibration back;
        try {
            back = parse(json);
        } catch (IllegalArgumentException e) {
            throw new IOException("NOT SAVED (would not read back: " + e.getMessage() + ") - the old calibration is kept");
        }
        if (!back.toJson().equals(json)) {
            throw new IOException("NOT SAVED (does not read back the same) - the old calibration is kept");
        }
        String why = validator == null ? null : validator.apply(back);
        if (why != null) {
            throw new IOException("NOT SAVED (" + why + ") - the old calibration is kept");
        }
        File dir = f.getAbsoluteFile().getParentFile();
        if (dir != null && !dir.isDirectory() && !dir.mkdirs()) {
            throw new IOException("cannot create " + dir);
        }
        File tmp = new File(dir, f.getName() + ".tmp");
        try (FileOutputStream out = new FileOutputStream(tmp)) {
            out.write(json.getBytes(StandardCharsets.UTF_8));
            out.flush();
            out.getFD().sync();
        }
        if (!renamer.rename(tmp, f)) {
            boolean gone = tmp.delete();
            throw new IOException("NOT SAVED (rename failed" + (gone ? "" : ", temp file left") + ") - the old "
                    + "calibration is kept");
        }
    }

    /**
     * null = usable; else why not. The gentle-pull AND the RT power must be there; every power inside the bench anchors
     * (free current <= ampsMaxAtFeed scaled with the power, free speed positive and >= speedMinFrac x the nominal free
     * speed), with a measured spin-up; at the gentle-pull power the highest current actually READ in the run must stay
     * taperMarginA below the MotorGuard taper and the guard must not have tapered (a taper would hide a grip). (The RT
     * power is not held to that: its spin-up from rest may taper on its own, and RT means "maybe loaded" anyway.)
     */
    public static String validate(RollerCalibration c, double feedPower, double rtPower, double ampsMaxAtFeed,
                                  double speedMinFrac, double nominalTicksPerSAtFull, double taperA,
                                  double taperMarginA) {
        if (c == null) {
            return "no calibration";
        }
        for (double p : new double[]{feedPower, rtPower}) {
            if (c.get(p) == null) {
                return String.format(Locale.US, "no entry for power %.2f", p);
            }
        }
        for (Entry e : c.entries()) {
            String why = validateEntry(e, feedPower, ampsMaxAtFeed, speedMinFrac, nominalTicksPerSAtFull);
            if (why != null) {
                return why;
            }
        }
        Entry feed = c.get(feedPower);
        if (feed.tapered) {
            return String.format(Locale.US, "power %.2f: the MotorGuard TAPERED during the run", feedPower);
        }
        if (!(feed.peakA <= taperA - taperMarginA)) {
            return String.format(Locale.US, "power %.2f: peak %.2f A read - too near the %.1f A taper", feedPower,
                    feed.peakA, taperA);
        }
        return null;
    }

    public static String validateEntry(Entry e, double feedPower, double ampsMaxAtFeed, double speedMinFrac,
                                       double nominalTicksPerSAtFull) {
        double maxA = ampsMaxAtFeed * e.power / feedPower, minVel = speedMinFrac * e.power * nominalTicksPerSAtFull;
        if (!(e.power > 0) || !(e.amps > 0.05)) {
            return String.format(Locale.US, "power %.2f: no current measured", e.power);
        }
        if (e.vel < 0) {
            return String.format(Locale.US, "power %.2f: speed NEGATIVE with positive power - the roller encoder / "
                    + "motor direction is reversed (fix the direction, then calibrate again)", e.power);
        }
        if (!(e.amps <= maxA)) {
            return String.format(Locale.US, "power %.2f: free current %.2f A > %.2f A (a ball / drag in the rollers?)",
                    e.power, e.amps, maxA);
        }
        if (!(e.vel >= minVel)) {
            return String.format(Locale.US, "power %.2f: free speed %.0f < %.0f ticks/s (a ball / drag?)",
                    e.power, e.vel, minVel);
        }
        if (!Double.isFinite(e.peakA)) {
            return String.format(Locale.US, "power %.2f: no peak current read", e.power);
        }
        if (!(e.spinK >= 0) || !Double.isFinite(e.spinK) || !(e.tauS > 0) || !Double.isFinite(e.tauS)
                || !(e.deadS >= 0) || !Double.isFinite(e.deadS)) {
            return String.format(Locale.US, "power %.2f: no spin-up measured (loop too slow?)", e.power);
        }
        return null;
    }

    /**
     * One measuring run at one power, started from rest: readings (time since the power went on, current, SIGNED
     * speed). The free level = the mean of the readings in the last settleWindowS (a negative mean speed = reversed
     * encoder, reported as such); dead time = until the speed passes 5 % of the free speed; tau = the time after that
     * to 63 %; spinK = mean extra current per unit of speed deficit over the readings >= 20 % below the free speed.
     */
    public static final class Run {
        public final double power;
        public double settleWindowS = 0.7;
        private final List<double[]> r = new ArrayList<>();
        private double peak = Double.NaN;
        private boolean tapered = false;

        /** the MotorGuard tapered the output during this run */
        public void noteTaper() {
            tapered = true;
        }

        public Run(double power) {
            this.power = power;
        }

        public void add(double sinceOnS, double amps, double vel) {
            if (Double.isFinite(amps)) {
                peak = Double.isNaN(peak) ? amps : Math.max(peak, amps);     // every current read while powered
            }
            if (Double.isFinite(sinceOnS) && Double.isFinite(amps) && Double.isFinite(vel)) {
                r.add(new double[]{sinceOnS, amps, vel});
            }
        }

        public int readings() {
            return r.size();
        }

        /** null when there are too few readings */
        public Entry result() {
            if (r.size() < 10) {
                return null;
            }
            double end = r.get(r.size() - 1)[0], a = 0, v = 0;
            int n = 0;
            for (double[] x : r) {
                if (x[0] >= end - settleWindowS) {
                    a += x[1];
                    v += x[2];
                    n++;
                }
            }
            if (n < 5) {
                return null;
            }
            a /= n;
            v /= n;
            if (v <= 0) {
                return new Entry(power, a, v, Double.NaN, Double.NaN, Double.NaN, peak, tapered);   // reversed encoder
            }
            double dead = crossing(0.05 * v), t63 = crossing(0.632 * v);
            double tau = Double.isFinite(dead) && Double.isFinite(t63) ? Math.max(1e-3, t63 - dead) : Double.NaN;
            double kSum = 0;
            int kN = 0;
            for (double[] x : r) {
                double deficit = 1 - x[2] / v;
                if (deficit >= 0.2) {
                    kSum += (x[1] - a) / deficit;
                    kN++;
                }
            }
            return new Entry(power, a, v, kN > 0 ? Math.max(0, kSum / kN) : Double.NaN, tau, dead, peak, tapered);
        }

        /** the time the speed first reaches level (linear between readings; from 0 at t = 0) */
        private double crossing(double level) {
            double prevT = 0, prevV = 0;
            for (double[] x : r) {
                if (x[2] >= level) {
                    return x[2] - prevV > 0 ? prevT + (x[0] - prevT) * (level - prevV) / (x[2] - prevV) : x[0];
                }
                prevT = x[0];
                prevV = x[2];
            }
            return Double.NaN;
        }
    }

    /** a strict little JSON reader: objects, arrays, numbers, strings, true / false / null; nothing may follow */
    private static final class Json {
        private static final java.util.regex.Pattern NUMBER =
                java.util.regex.Pattern.compile("-?(0|[1-9][0-9]*)(\\.[0-9]+)?([eE][+-]?[0-9]+)?");
        private final String s;
        private int i = 0;

        Json(String s) {
            this.s = s;
        }

        Object document() {
            Object v = value();
            ws();
            if (i != s.length()) {
                throw err("trailing text");
            }
            return v;
        }

        private IllegalArgumentException err(String what) {
            return new IllegalArgumentException("malformed JSON at " + i + ": " + what);
        }

        private void ws() {
            while (i < s.length() && Character.isWhitespace(s.charAt(i))) {
                i++;
            }
        }

        private Object value() {
            ws();
            if (i >= s.length()) {
                throw err("unexpected end");
            }
            char c = s.charAt(i);
            if (c == '{') {
                return object();
            }
            if (c == '[') {
                return array();
            }
            if (c == '"') {
                return string();
            }
            for (String lit : new String[]{"true", "false", "null"}) {
                if (s.startsWith(lit, i)) {
                    i += lit.length();
                    return lit.equals("null") ? null : Boolean.valueOf(lit);
                }
            }
            return number();
        }

        private Map<String, Object> object() {
            Map<String, Object> m = new LinkedHashMap<>();
            i++;
            ws();
            if (i < s.length() && s.charAt(i) == '}') {
                i++;
                return m;
            }
            while (true) {
                ws();
                if (i >= s.length() || s.charAt(i) != '"') {
                    throw err("key expected");
                }
                String k = string();
                ws();
                if (i >= s.length() || s.charAt(i) != ':') {
                    throw err("':' expected");
                }
                i++;
                m.put(k, value());
                ws();
                if (i >= s.length()) {
                    throw err("unexpected end");
                }
                char c = s.charAt(i++);
                if (c == '}') {
                    return m;
                }
                if (c != ',') {
                    throw err("',' or '}' expected");
                }
            }
        }

        private List<Object> array() {
            List<Object> l = new ArrayList<>();
            i++;
            ws();
            if (i < s.length() && s.charAt(i) == ']') {
                i++;
                return l;
            }
            while (true) {
                l.add(value());
                ws();
                if (i >= s.length()) {
                    throw err("unexpected end");
                }
                char c = s.charAt(i++);
                if (c == ']') {
                    return l;
                }
                if (c != ',') {
                    throw err("',' or ']' expected");
                }
            }
        }

        private String string() {
            int start = ++i;
            while (i < s.length() && s.charAt(i) != '"') {
                if (s.charAt(i) == '\\') {
                    throw err("escapes not supported");
                }
                i++;
            }
            if (i >= s.length()) {
                throw err("unterminated string");
            }
            return s.substring(start, i++);
        }

        private Double number() {
            int start = i;
            while (i < s.length() && "+-0123456789.eE".indexOf(s.charAt(i)) >= 0) {
                i++;
            }
            if (start == i) {
                throw err("value expected");
            }
            String tok = s.substring(start, i);
            // the JSON number grammar exactly (no '+', no leading zeros, no '1.' / '.5'), and a FINITE value
            if (!NUMBER.matcher(tok).matches()) {
                throw err("bad number " + tok);
            }
            double v = Double.parseDouble(tok);
            if (!Double.isFinite(v)) {
                throw err("non-finite number " + tok);
            }
            return v;
        }
    }
}
