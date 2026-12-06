package org.firstinspires.ftc.teamcode.lr1.hw;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Writes test data to /sdcard/lr1/&lt;name&gt;_&lt;date&gt;.csv on the Control Hub (copied from biobuzz.CsvLog).
 * Copy logs to a laptop with:  adb pull /sdcard/lr1
 * A logging failure never stops the OpMode; it only disables the log.
 */
public class CsvLog {
    private BufferedWriter out;
    private final String fileName;
    private int rows = 0;
    private boolean closed = false;
    private long lastFlushMs = System.currentTimeMillis();

    /**
     * the LR1 folder on the hub: AppUtil.ROOT_FOLDER (Environment.getExternalStorageDirectory() =
     * /storage/emulated/0, which /sdcard points to) + "lr1" - the CSV logs and roller_cal.json live here
     */
    public static File dir() {
        return new File(AppUtil.ROOT_FOLDER, LR1Config.LOG_DIR);
    }

    public CsvLog(String name, String... header) {
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        fileName = name + "_" + stamp + ".csv";
        try {
            File dir = dir();
            if (!dir.exists() && !dir.mkdirs()) {
                throw new IOException("cannot create " + dir);
            }
            File f = new File(dir, fileName);
            out = new BufferedWriter(new FileWriter(f));
            row((Object[]) header);
            rows = 0;
            android.util.Log.i("LR1CsvLog", "logging to " + f.getAbsolutePath());
        } catch (IOException | RuntimeException e) {
            out = null;
            android.util.Log.e("LR1CsvLog", "cannot log " + fileName + ": " + e);   // 4 Dec: was silent
        }
    }

    public void row(Object... values) {
        if (out == null) {
            return;
        }
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < values.length; i++) {
            if (i > 0) {
                sb.append(',');
            }
            Object v = values[i];
            String s;
            if (v instanceof Double) {
                double d = (Double) v;
                s = Double.isNaN(d) ? "" : String.format(Locale.US, "%.4f", d);
            } else {
                s = String.valueOf(v);
            }
            if (s.contains(",") || s.contains("\"")) {
                s = "\"" + s.replace("\"", "\"\"") + "\"";
            }
            sb.append(s);
        }
        try {
            out.write(sb.toString());
            out.newLine();
            rows++;
            long now = System.currentTimeMillis();
            if (now - lastFlushMs > 1000) {                 // survive a power cut: at most 1 s of data lost
                out.flush();
                lastFlushMs = now;
            }
        } catch (IOException e) {
            out = null;
        }
    }

    public String status() {
        if (closed) {
            return "saved /sdcard/lr1/" + fileName + " (" + rows + " rows)";
        }
        return out == null ? "NOT LOGGING (storage error)" : "/sdcard/lr1/" + fileName + " (" + rows + " rows)";
    }

    public void close() {
        if (out == null) {
            return;
        }
        try {
            out.close();
        } catch (IOException ignored) {
        }
        out = null;
        closed = true;
    }
}
