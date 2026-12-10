package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.io.File;
import java.nio.file.Files;
import java.util.List;

public class ShotBookTest {

    private static ShotBook.Point pt(double dist, double rpm, int made, int shots, String cell) {
        ShotBook.Point p = new ShotBook.Point();
        p.distIn = dist;
        p.rpm = rpm;
        p.made = made;
        p.shots = shots;
        p.cell = cell;
        p.x = 10;
        p.y = 20;
        return p;
    }

    @Test
    public void workedRule() {
        assertTrue(pt(40, 2600, 0, 0, "AUDIENCE").worked(0.75));      // no count = it worked
        assertTrue(pt(40, 2600, 3, 4, "AUDIENCE").worked(0.75));
        assertFalse(pt(40, 2600, 2, 4, "AUDIENCE").worked(0.75));
        assertTrue(pt(40, 2600, 2, 4, "AUDIENCE").worked(0.5));
    }

    @Test
    public void binsAverageAndSort() {
        ShotBook b = new ShotBook();
        b.add(pt(60, 2700, 4, 4, "AUDIENCE"));
        b.add(pt(40, 2600, 4, 4, "AUDIENCE"));
        b.add(pt(41, 2620, 3, 4, "AUDIENCE"));
        b.add(pt(41, 3000, 1, 4, "AUDIENCE"));      // missed: not in the table
        b.add(pt(50, 2900, 4, 4, "REAR"));          // other CELL
        List<ShotBook.Row> rows = b.table(3, 0.75, "RED", "AUDIENCE");
        assertEquals(2, rows.size());
        assertEquals(40.5, rows.get(0).distIn, 1e-9);
        assertEquals(2610, rows.get(0).rpm, 1e-9);
        assertEquals(2, rows.get(0).points);
        assertEquals(60, rows.get(1).distIn, 1e-9);
        assertEquals(3, b.table(3, 0.75, null, null).size());
        String java = ShotBook.javaArrays(rows);
        assertEquals("DISTANCE_IN = {40.5, 60.0};\nRPM = {2610, 2700};", java);
        // the table can be used as a ShotTable (strictly increasing distances)
        double[] d = {rows.get(0).distIn, rows.get(1).distIn}, r = {rows.get(0).rpm, rows.get(1).rpm};
        assertEquals(2655, new ShotTable(d, r).rpmAt(50.25), 1e-9);
    }

    @Test
    public void csvRoundTripAndUndo() throws Exception {
        File dir = Files.createTempDirectory("shotbook").toFile();
        File f = new File(new File(dir, "sub"), "shot_points.csv");
        ShotBook b = new ShotBook();
        ShotBook.Point p = pt(45.25, 2650, 3, 4, "REAR");
        p.note = "left side, bounced, then in";
        p.pose = "fused, tag 0.4 s";
        b.add(p);
        b.add(pt(70, 2800, 0, 0, "AUDIENCE"));
        b.save(f);
        ShotBook c = new ShotBook();
        assertEquals(2, c.load(f));
        ShotBook.Point q = c.points().get(0);
        assertEquals(45.25, q.distIn, 1e-9);
        assertEquals(2650, q.rpm, 1e-9);
        assertEquals("REAR", q.cell);
        assertEquals("left side; bounced; then in", q.note);
        c.removeLast();
        c.save(f);
        ShotBook d = new ShotBook();
        assertEquals(1, d.load(f));
        assertEquals(0, d.skipped());
        java.nio.file.Files.write(f.toPath(), (ShotBook.HEADER + "\n\"quoted\",x\n\n" + pt(50, 2700, 1, 1, "REAR").csv()
                + "\n").getBytes());
        ShotBook e = new ShotBook();
        assertEquals(1, e.load(f));
        assertEquals("a broken line is counted", 1, e.skipped());
        assertEquals(0, new ShotBook().load(new File(dir, "missing.csv")));
    }

    @Test
    public void parseRejectsHeaderAndJunk() {
        assertNull(ShotBook.Point.parse(ShotBook.HEADER));
        assertNull(ShotBook.Point.parse("a,b"));
        assertNull(ShotBook.Point.parse(null));
        assertEquals("(no worked points yet)", ShotBook.javaArrays(new ShotBook().table(3, 0.75, null, null)));
    }
}
