package org.firstinspires.ftc.teamcode.lr1.logic;

import java.io.File;
import java.io.IOException;
import java.io.ByteArrayOutputStream;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Collection;
import java.util.List;
import java.util.Locale;
import java.util.TreeMap;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Review round 20: the KNOWN-CLEAR pit calibration of the intake rollers - the only anchor that lets the driver map
 * believe "no ball in the rollers". Measured by the bench OpMode "LR1 Roller Calibrate (rollers EMPTY)" with the
 * rollers checked empty by the coach: per power the settled free-running current and speed, the spin-up time constant
 * and the spin-up current per unit of speed deficit. Saved as /sdcard/lr1/roller_cal.json, loaded by the TeleOp at
 * INIT. Pure Java (parse / validate / measure are unit tested).
 */
public final class RollerCalibration {
    public static final String FILE_NAME = "roller_cal.json";

    /** one power: free current (A), free speed (ticks/s), spin-up current per unit deficit (A), spin-up tau (s) */
    public static final class Entry {
        public final double power, amps, vel, spinK, tauS;

        public Entry(double power, double amps, double vel, double spinK, double tauS) {
            this.power = power;
            this.amps = amps;
            this.vel = vel;
            this.spinK = spinK;
            this.tauS = tauS;
        }
    }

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
                    "{\"power\": %.3f, \"amps\": %.4f, \"vel\": %.2f, \"spinK\": %.4f, \"tauS\": %.4f}",
                    e.power, e.amps, e.vel, e.spinK, e.tauS));
            first = false;
        }
        return b.append("]}").toString();
    }

    private static final Pattern NUM = Pattern.compile("\"(\\w+)\"\\s*:\\s*(-?[0-9.eE+-]+|NaN)");
    private static final Pattern OBJ = Pattern.compile("\\{([^{}]*)\\}");

    /** parses {@link #toJson()} output; throws IllegalArgumentException on anything else */
    public static RollerCalibration parse(String json) {
        if (json == null) {
            throw new IllegalArgumentException("empty");
        }
        int at = json.indexOf("\"entries\"");
        if (at < 0) {
            throw new IllegalArgumentException("no entries");
        }
        Matcher ts = Pattern.compile("\"timestampMs\"\\s*:\\s*(\\d+)").matcher(json);
        long stamp = ts.find() ? Long.parseLong(ts.group(1)) : 0;
        List<Entry> list = new ArrayList<>();
        Matcher o = OBJ.matcher(json.substring(at));
        while (o.find()) {
            TreeMap<String, Double> f = new TreeMap<>();
            Matcher n = NUM.matcher(o.group(1));
            while (n.find()) {
                try {
                    f.put(n.group(1), Double.parseDouble(n.group(2)));
                } catch (NumberFormatException ex) {
                    throw new IllegalArgumentException("bad number " + n.group(2));
                }
            }
            for (String k : new String[]{"power", "amps", "vel", "spinK", "tauS"}) {
                if (!f.containsKey(k)) {
                    throw new IllegalArgumentException("entry without " + k);
                }
            }
            list.add(new Entry(f.get("power"), f.get("amps"), f.get("vel"), f.get("spinK"), f.get("tauS")));
        }
        if (list.isEmpty()) {
            throw new IllegalArgumentException("no entries");
        }
        return new RollerCalibration(stamp, list);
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

    public void save(File f) throws IOException {
        File dir = f.getParentFile();
        if (dir != null && !dir.isDirectory() && !dir.mkdirs()) {
            throw new IOException("cannot create " + dir);
        }
        try (OutputStream out = new FileOutputStream(f)) {
            out.write(toJson().getBytes(StandardCharsets.UTF_8));
        }
    }

    /**
     * null = usable; else why not. Every power must be inside the bench anchors (free current <= ampsMaxAtFeed scaled
     * with the power, free speed >= speedMinFrac x the nominal free speed at that power), with a measured spin-up
     * (finite spinK >= 0, tau > 0); the gentle-pull power must be there.
     */
    public static String validate(RollerCalibration c, double feedPower, double ampsMaxAtFeed, double speedMinFrac,
                                  double nominalTicksPerSAtFull) {
        if (c == null) {
            return "no calibration";
        }
        if (c.get(feedPower) == null) {
            return String.format(Locale.US, "no entry for the gentle-pull power %.2f", feedPower);
        }
        for (Entry e : c.entries()) {
            String why = validateEntry(e, feedPower, ampsMaxAtFeed, speedMinFrac, nominalTicksPerSAtFull);
            if (why != null) {
                return why;
            }
        }
        return null;
    }

    public static String validateEntry(Entry e, double feedPower, double ampsMaxAtFeed, double speedMinFrac,
                                       double nominalTicksPerSAtFull) {
        double maxA = ampsMaxAtFeed * e.power / feedPower, minVel = speedMinFrac * e.power * nominalTicksPerSAtFull;
        if (!(e.power > 0) || !(e.amps > 0.05)) {
            return String.format(Locale.US, "power %.2f: no current measured", e.power);
        }
        if (!(e.amps <= maxA)) {
            return String.format(Locale.US, "power %.2f: free current %.2f A > %.2f A (a ball / drag in the rollers?)",
                    e.power, e.amps, maxA);
        }
        if (!(e.vel >= minVel)) {
            return String.format(Locale.US, "power %.2f: free speed %.0f < %.0f ticks/s (a ball / drag / wrong sign?)",
                    e.power, e.vel, minVel);
        }
        if (!(e.spinK >= 0) || !Double.isFinite(e.spinK) || !(e.tauS > 0) || !Double.isFinite(e.tauS)) {
            return String.format(Locale.US, "power %.2f: no spin-up measured (loop too slow?)", e.power);
        }
        return null;
    }

    /**
     * One measuring run at one power, started from rest: readings (time since the power went on, current, speed).
     * The free level = the mean of the readings in the last settleWindowS; tau = time to 63 % of the free speed; spinK
     * = mean extra current per unit of speed deficit over the readings >= 20 % below the free speed.
     */
    public static final class Run {
        public final double power;
        public double settleWindowS = 0.7;
        private final List<double[]> r = new ArrayList<>();

        public Run(double power) {
            this.power = power;
        }

        public void add(double sinceOnS, double amps, double vel) {
            if (Double.isFinite(sinceOnS) && Double.isFinite(amps) && Double.isFinite(vel)) {
                r.add(new double[]{sinceOnS, amps, Math.abs(vel)});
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
            double tau = Double.NaN, prevT = 0, prevV = 0;
            for (double[] x : r) {
                if (x[2] >= 0.632 * v) {
                    tau = x[2] - prevV > 0 ? prevT + (x[0] - prevT) * (0.632 * v - prevV) / (x[2] - prevV) : x[0];
                    break;
                }
                prevT = x[0];
                prevV = x[2];
            }
            double kSum = 0;
            int kN = 0;
            for (double[] x : r) {
                double deficit = v > 0 ? 1 - x[2] / v : 0;
                if (deficit >= 0.2) {
                    kSum += (x[1] - a) / deficit;
                    kN++;
                }
            }
            return new Entry(power, a, v, kN > 0 ? Math.max(0, kSum / kN) : Double.NaN, tau);
        }
    }
}
