package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;

public class CellCheckTest {

    /** GARDEN volley (review 12 Dec): a NEW UP frame right before the feed; the aim's old UP verdict is not enough. */
    @Test
    public void gardenFeedNeedsAFreshUpFrame() {
        ArrayList<Double> h = new ArrayList<>(Arrays.asList(46.0, 46.2, 46.1, 46.3, 46.0));
        int before = h.size();
        assertTrue("the aim said UP", CellCheck.up(h));
        assertFalse("no new frame since the aim", CellCheck.freshUp(h, before));
        h.add(30.5);                                                        // tipped during the settle
        assertFalse("a new DOWN frame stops it, though the median is still UP", CellCheck.freshUp(h, before));
        h.remove(h.size() - 1);
        h.add(46.2);
        assertTrue(CellCheck.freshUp(h, before));
    }

    /**
     * Review 12 Dec, round 2: a stalled camera hands out an old, unread frame once. The verifying frame must be CAPTURED
     * after the settle + flywheel moment, and at most 0.3 s old when the first pocket starts.
     */
    @Test
    public void gardenFeedFrameMustBeCapturedAfterTheSettleAndRecent() {
        long ready = 5_000_000_000L, ms = 1_000_000L;
        assertFalse("captured before the settle ended (stale, unread)", CellCheck.capturedAfter(ready - 200 * ms, ready,
                ready + 50 * ms));
        assertFalse("captured exactly then", CellCheck.capturedAfter(ready, ready, ready + 50 * ms));
        assertTrue(CellCheck.capturedAfter(ready + 30 * ms, ready, ready + 80 * ms));
        assertFalse("no capture time", CellCheck.capturedAfter(0, ready, ready + 80 * ms));
        assertFalse("a frame from the future: another clock", CellCheck.capturedAfter(ready + 900 * ms, ready,
                ready + 80 * ms));
        long frame = ready + 30 * ms;
        assertTrue("first pocket 0.1 s after the capture", CellCheck.stillRecent(frame, frame + 100 * ms));
        assertTrue(CellCheck.stillRecent(frame, frame + 300 * ms));
        assertFalse("0.31 s: too old, POLLEN kept", CellCheck.stillRecent(frame, frame + 310 * ms));
        assertFalse(CellCheck.stillRecent(frame, frame - 10 * ms));
        assertFalse(CellCheck.stillRecent(0, frame));
    }

    /**
     * Review 12 Dec, round 3: one buffered pre-settle frame can be stamped after the ready moment. The first frame
     * stamped after it never verifies UP; a second, distinct (newer) frame does.
     */
    @Test
    public void gardenFeedUsesTheSecondFrameAfterTheSettle() {
        long ready = 5_000_000_000L, ms = 1_000_000L;
        CellCheck.SecondFrame f = new CellCheck.SecondFrame(ready);
        assertEquals("stamped before the ready moment", CellCheck.SecondFrame.Verdict.IGNORE,
                f.offer(ready - 40 * ms, ready + 10 * ms));
        assertEquals("first after it: maybe a buffered old frame", CellCheck.SecondFrame.Verdict.FIRST,
                f.offer(ready + 20 * ms, ready + 30 * ms));
        assertEquals("the same frame again is not a second one", CellCheck.SecondFrame.Verdict.IGNORE,
                f.offer(ready + 20 * ms, ready + 60 * ms));
        assertEquals("older than the first", CellCheck.SecondFrame.Verdict.IGNORE, f.offer(ready + 10 * ms, ready + 70 * ms));
        assertEquals(CellCheck.SecondFrame.Verdict.USE, f.offer(ready + 70 * ms, ready + 90 * ms));
        assertEquals("no capture time never counts", CellCheck.SecondFrame.Verdict.IGNORE,
                new CellCheck.SecondFrame(ready).offer(0, ready + 90 * ms));
    }

    /** The real readings at the S1 shot spot fall clearly on their side of the threshold. */
    @Test
    public void realReadingsAreClear() {
        for (double up : new double[]{46.1, 46.3}) {                       // 9 Nov, our CELL up
            assertTrue(up + " in is UP", CellCheck.up(up));
            assertTrue("at least 6 in of margin", up - CellCheck.UP_MIN_HEIGHT_IN >= 6.0);
        }
        for (double down : new double[]{29.3, 31.0, 32.1}) {               // 13 Nov, practice HIVE left tipped
            assertFalse(down + " in is DOWN", CellCheck.up(down));
            assertTrue("at least 6 in of margin", CellCheck.UP_MIN_HEIGHT_IN - down >= 6.0);
        }
    }

    /** One odd frame can't flip the verdict either way. */
    @Test
    public void medianIgnoresOneOddFrame() {
        assertTrue(CellCheck.up(CellCheck.median(Arrays.asList(46.0, 46.2, 31.0, 46.3, 46.1))));
        assertFalse(CellCheck.up(CellCheck.median(Arrays.asList(30.0, 31.2, 47.0, 29.8, 30.5))));
    }

    /** Only the last FRAMES heights count (the end of the aim, at the final heading). */
    @Test
    public void usesTheLastFrames() {
        ArrayList<Double> h = new ArrayList<>(Arrays.asList(30.0, 30.0, 30.0, 30.0, 30.0));
        h.addAll(Collections.nCopies(CellCheck.FRAMES, 46.0));
        assertEquals(46.0, CellCheck.median(h), 1e-9);
        assertEquals(46.0, CellCheck.median(Arrays.asList(46.0)), 1e-9);
        assertEquals(45.0, CellCheck.median(Arrays.asList(44.0, 46.0)), 1e-9);
    }

    /** No frames: no verdict, and "not up" (the op mode only asks when it saw the CELL). */
    @Test
    public void noFramesIsNotUp() {
        assertTrue(Double.isNaN(CellCheck.median(new ArrayList<Double>())));
        assertFalse(CellCheck.up(Double.NaN));
        assertFalse(CellCheck.up(new ArrayList<Double>()));
    }

    /** The aim verdict: a steady UP fires; a latest frame reading DOWN vetoes it, even when the median is still UP. */
    @Test
    public void latestDownFrameVetoesTheShot() {
        assertTrue(CellCheck.up(Arrays.asList(46.1, 46.2, 46.3)));
        assertTrue(CellCheck.up(Arrays.asList(46.2)));
        assertTrue(CellCheck.up(Arrays.asList(31.0, 46.0, 46.2, 46.1, 46.3)));      // one odd early frame
        assertFalse(CellCheck.up(Arrays.asList(46.0, 46.2, 30.5)));                 // just tipped?
        assertFalse(CellCheck.up(Arrays.asList(46.0, 30.2, 30.5, 46.1)));           // median DOWN
        assertFalse(CellCheck.up(Arrays.asList(30.0, 31.0, 32.0)));
    }

    /**
     * Only the CELL in front of the shot spot counts, whatever its name: measured floor distances of the CELL in front
     * (36.2 / 37.1 in on 13 Nov, 38.9 / 39.4 in on 9 Nov) and of the far CELL (55.5-69.0 in, 13-14 Nov).
     */
    @Test
    public void onlyTheCellInFrontCounts() {
        for (double near : new double[]{36.2, 37.1, 38.9, 39.4}) {
            assertTrue(near + " in is in front", CellCheck.front(near));
            assertTrue("at least 7 in of margin", CellCheck.FRONT_MAX_FLOOR_IN - near >= 7.0);
        }
        for (double far : new double[]{55.5, 67.1, 67.2, 68.7, 69.0}) {
            assertFalse(far + " in is the far CELL", CellCheck.front(far));
            assertTrue("at least 8 in of margin", far - CellCheck.FRONT_MAX_FLOOR_IN >= 8.0);
        }
        assertFalse(CellCheck.front(Double.NaN));
    }
}
