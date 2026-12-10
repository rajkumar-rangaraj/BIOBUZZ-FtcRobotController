package org.firstinspires.ftc.teamcode.lr1.logic;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Shot points measured on the field by hand (LR1 Shot Table Builder, 10 Dec): where the robot was (Pedro pose),
 * the table distance to the CELL, the RPM shot, and how many went in. The points keep the full pose, so a pose-based
 * table can be made from the same file later; {@link #table} turns the WORKED points into a distance -> RPM table in
 * {@link ShotTableData}'s format. Pure Java (unit tested); the file is plain CSV, one point per line.
 */
public class ShotBook {
    public static final String HEADER =
            "time,alliance,cell,x_in,y_in,heading_deg,dist_in,rpm,made,shots,table_rpm,pose,note";

    public static final class Point {
        public String time = "", alliance = "RED", cell = "AUDIENCE", pose = "", note = "";
        public double x, y, headingDeg, distIn, rpm, tableRpm;
        public int made, shots;

        /** shots 0 = "this RPM worked" (no count given); else made / shots >= minFraction */
        public boolean worked(double minFraction) {
            return shots <= 0 ? made >= 0 : made >= Math.ceil(minFraction * shots - 1e-9);
        }

        public String csv() {
            return String.format(Locale.US, "%s,%s,%s,%.2f,%.2f,%.1f,%.2f,%.0f,%d,%d,%.0f,%s,%s", clean(time),
                    clean(alliance), clean(cell), x, y, headingDeg, distIn, rpm, made, shots, tableRpm, clean(pose),
                    clean(note));
        }

        /** null for a header / broken line */
        public static Point parse(String line) {
            if (line == null) {
                return null;
            }
            String[] c = line.split(",", -1);
            if (c.length < 13) {
                return null;
            }
            try {
                Point p = new Point();
                p.time = c[0];
                p.alliance = c[1];
                p.cell = c[2];
                p.x = Double.parseDouble(c[3]);
                p.y = Double.parseDouble(c[4]);
                p.headingDeg = Double.parseDouble(c[5]);
                p.distIn = Double.parseDouble(c[6]);
                p.rpm = Double.parseDouble(c[7]);
                p.made = Integer.parseInt(c[8]);
                p.shots = Integer.parseInt(c[9]);
                p.tableRpm = c[10].isEmpty() ? Double.NaN : Double.parseDouble(c[10]);
                p.pose = c[11];
                p.note = c[12];
                return Double.isFinite(p.distIn) && Double.isFinite(p.rpm) ? p : null;
            } catch (NumberFormatException e) {
                return null;
            }
        }
    }

    /** commas / line breaks would break the CSV */
    static String clean(String s) {
        return s == null ? "" : s.replace(',', ';').replace('\n', ' ').replace('\r', ' ').trim();
    }

    private final List<Point> points = new ArrayList<>();
    private int skipped = 0;

    /** non-empty lines of the last {@link #load} that were not a point (the header excluded) */
    public int skipped() {
        return skipped;
    }

    public List<Point> points() {
        return Collections.unmodifiableList(points);
    }

    public int size() {
        return points.size();
    }

    public void add(Point p) {
        points.add(p);
    }

    public Point removeLast() {
        return points.isEmpty() ? null : points.remove(points.size() - 1);
    }

    /** one table row: mean distance and mean RPM of the worked points in one distance bin */
    public static final class Row {
        public final double distIn, rpm;
        public final int points;

        Row(double distIn, double rpm, int points) {
            this.distIn = distIn;
            this.rpm = rpm;
            this.points = points;
        }
    }

    /**
     * The worked points of one alliance + CELL (null = all), sorted by distance and grouped: a row takes every point
     * within {@code binIn} of the row's FIRST (closest) point, averaged. Distances come out strictly increasing.
     */
    public List<Row> table(double binIn, double minFraction, String alliance, String cell) {
        List<Point> use = new ArrayList<>();
        for (Point p : points) {
            if (p.worked(minFraction) && (alliance == null || alliance.equalsIgnoreCase(p.alliance))
                    && (cell == null || cell.equalsIgnoreCase(p.cell))) {
                use.add(p);
            }
        }
        Collections.sort(use, (a, b) -> Double.compare(a.distIn, b.distIn));
        List<Row> rows = new ArrayList<>();
        double bin = Math.max(0, binIn), start = Double.NaN, sumD = 0, sumR = 0;
        int n = 0;
        for (Point p : use) {
            if (n > 0 && p.distIn - start >= bin && p.distIn > sumD / n) {
                rows.add(new Row(sumD / n, sumR / n, n));
                n = 0;
                sumD = sumR = 0;
            }
            if (n == 0) {
                start = p.distIn;
            }
            sumD += p.distIn;
            sumR += p.rpm;
            n++;
        }
        if (n > 0) {
            rows.add(new Row(sumD / n, sumR / n, n));
        }
        return rows;
    }

    /** the table as ShotTableData lines (paste them there), or a note when it is empty */
    public static String javaArrays(List<Row> rows) {
        if (rows.isEmpty()) {
            return "(no worked points yet)";
        }
        StringBuilder d = new StringBuilder("DISTANCE_IN = {"), r = new StringBuilder("RPM = {");
        for (int i = 0; i < rows.size(); i++) {
            String sep = i == 0 ? "" : ", ";
            d.append(sep).append(String.format(Locale.US, "%.1f", rows.get(i).distIn));
            r.append(sep).append(String.format(Locale.US, "%.0f", rows.get(i).rpm));
        }
        return d.append("};\n").append(r).append("};").toString();
    }

    /** read a points file (missing = empty); returns the number of points read */
    public int load(File f) throws IOException {
        if (!f.exists()) {
            return 0;
        }
        int n = 0;
        try (BufferedReader in = new BufferedReader(new FileReader(f))) {
            String line;
            while ((line = in.readLine()) != null) {
                Point p = Point.parse(line);
                if (p != null) {
                    points.add(p);
                    n++;
                } else if (!line.trim().isEmpty() && !line.startsWith("time,")) {
                    skipped++;
                }
            }
        }
        return n;
    }

    /** write all points (whole file, so an UNDO really removes the line) */
    public void save(File f) throws IOException {
        File dir = f.getParentFile();
        if (dir != null && !dir.exists() && !dir.mkdirs()) {
            throw new IOException("cannot create " + dir);
        }
        File tmp = new File(f.getPath() + ".tmp");
        try (BufferedWriter out = new BufferedWriter(new FileWriter(tmp))) {
            out.write(HEADER);
            out.newLine();
            for (Point p : points) {
                out.write(p.csv());
                out.newLine();
            }
        }
        // Android: renameTo replaces the old file in one step; a desktop JVM on Windows refuses, so only then delete
        if (!tmp.renameTo(f) && !(f.delete() && tmp.renameTo(f))) {
            throw new IOException("cannot replace " + f + " (new copy left in " + tmp.getName() + ")");
        }
    }
}
