package org.firstinspires.ftc.teamcode.lr1.pedro;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Arrays;

public class LegStatsTest {
    private static LegStats leg(String name, double target, double peak, double seconds, boolean done) {
        LegStats s = new LegStats(name, target);
        s.start(10, 0, 0);
        s.sample(10 + seconds / 2, 0, 12, peak);
        s.finish(10 + seconds, 0, 24, done);
        return s;
    }

    @Test
    public void timeDistanceAndSpeeds() {
        LegStats s = leg("LEFT", 18, 16, 2.0, true);
        assertEquals(2.0, s.seconds(), 1e-9);
        assertEquals(24.0, s.distance(), 1e-9);
        assertEquals(12.0, s.avgSpeed(), 1e-9);
        assertEquals(16.0, s.peakSpeed(), 1e-9);
        assertEquals(LegStats.Verdict.OK, s.verdict());
    }

    @Test
    public void verdicts() {
        assertEquals(LegStats.Verdict.SLOW, leg("LEFT", 18, 4, 9, true).verdict());   // the 6 Dec crawl
        assertEquals(LegStats.Verdict.STALLED, leg("LEFT", 18, 16, 8, false).verdict());
    }

    @Test
    public void overallPassOnlyWhenEveryLegIsOkAndPointsAtSideways() {
        LegStats ok = leg("FORWARD", 23, 20, 1.5, true), slow = leg("LEFT", 18, 3, 8, true);
        assertTrue(LegStats.overall(Arrays.asList(ok, ok), Arrays.asList(true, false)).startsWith("PASS"));
        String r = LegStats.overall(Arrays.asList(slow, ok), Arrays.asList(true, false));
        assertTrue(r, r.startsWith("FAIL: LEFT SLOW") && r.contains("sideways too weak"));
        r = LegStats.overall(Arrays.asList(ok, slow), Arrays.asList(true, false));
        assertTrue(r, r.startsWith("FAIL") && !r.contains("sideways too weak"));
    }
}
