package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class EventMatcherTest {
    @Test
    public void scoresHitsMissesDoublesPairsAndFalseEdges() {
        EventMatcher m = new EventMatcher();
        m.addTruth(1.0, 1);   // hit
        m.addTruth(3.0, 1);   // miss
        m.addTruth(5.0, 1);   // double
        m.addTruth(7.0, 2);   // pair resolved
        m.addTruth(9.0, 2);   // pair merged
        m.addEdge(1.1);
        m.addEdge(5.05);
        m.addEdge(5.3);
        m.addEdge(7.0);
        m.addEdge(7.2);
        m.addEdge(9.1);
        m.addEdge(11.5);      // false
        EventMatcher.Result r = m.evaluate();
        assertEquals(3, r.singles);
        assertEquals(1, r.singleHit);
        assertEquals(1, r.singleMiss);
        assertEquals(1, r.singleDouble);
        assertEquals(2, r.pairs);
        assertEquals(1, r.pairResolved);
        assertEquals(1, r.pairMerged);
        assertEquals(1, r.falseEdges);
        assertEquals(7, m.truthBalls());
    }

    @Test
    public void earlyEdgeBeforeALatePressStillCounts() {
        EventMatcher m = new EventMatcher();
        m.addTruth(2.0, 1);
        m.addEdge(1.7);
        assertEquals(1, m.evaluate().singleHit);
    }
}
