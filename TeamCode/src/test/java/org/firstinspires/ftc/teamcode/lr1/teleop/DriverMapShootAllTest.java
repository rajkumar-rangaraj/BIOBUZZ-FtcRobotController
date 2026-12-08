package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * 7 Dec (coach): RED / BLUE shooting - the kicker runs BY ITSELF only while the blocker is open and every gate passes
 * (aimed, in range, flywheel ready, slow, turret in the LOAD RANGE ...); RB TAP = SHOOT ALL (feeds by itself until STACK
 * EMPTY, pauses in a dip / when a gate is lost); RB again or B = stop; RB held with the flywheel off = store only.
 * Simulated on SimRobot (DriverMapHarness) with its safety checks every step.
 */
public class DriverMapShootAllTest {
    private static void noViolations(DriverMapHarness s) {
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    /** every step: a running kicker means the gate is OPEN, the turret aimed and the flywheel in its ready band */
    private static void watchKicker(DriverMapHarness s, int[] bad) {
        s.beforeSim = o -> {
            if (o.kicker != 0 && !(s.logic.gate() == DriverMapLogic.Gate.OPEN && s.logic.aimed() && s.in.shooterReady
                    && org.firstinspires.ftc.teamcode.lr1.logic.ReadyGate.shooterInBand(s.in.shooterRpm, o.shooterRpm))) {
                bad[0]++;
            }
        };
    }

    @Test
    public void rbTapShootsOneToFourBallsWithNothingHeldBothAlliances() {
        for (FieldConstants.Alliance a : FieldConstants.Alliance.values()) {
            for (int n = 1; n <= 4; n++) {
                DriverMapHarness s = new DriverMapHarness(a, true);
                int[] bad = {0};
                watchKicker(s, bad);
                s.preload(n);
                s.tap("x");
                s.tap("rb");                                 // ONE tap right after X: waits for the gates, then all
                String at = a + " " + n + " balls " + s.gateLog;
                assertTrue(at, s.logic.volley());
                assertTrue(at, s.runUntil(12, () -> !s.logic.volley()));
                assertEquals(at, "STACK EMPTY", s.logic.volleyEnd());
                assertEquals(at, n, s.sim.fired);
                assertTrue(s.runUntil(2, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
                s.run(1.0);
                assertEquals("stays closed after STACK EMPTY", DriverMapLogic.Gate.CLOSED, s.logic.gate());
                assertEquals(0, s.out.kicker, 0);
                assertTrue(s.logic.lastButton(), s.logic.lastButton().startsWith("RB -> SHOOT ALL ended: STACK EMPTY"));
                assertEquals(at, "", s.badShots());
                assertEquals("kicker only with the gate open + every gate", 0, bad[0]);
                noViolations(s);
            }
        }
    }

    @Test
    public void theKickerRunsByItselfOnlyWithTheGatesAndNeverBeforeX() {
        DriverMapHarness s = new DriverMapHarness();
        int[] bad = {0};
        watchKicker(s, bad);
        s.preload(2);
        s.run(2.0);
        assertEquals("aim off: no flywheel, no kicker", 0, s.out.kicker, 0);
        s.tap("x");
        assertTrue(s.runUntil(5, () -> s.out.kicker != 0));
        assertEquals("no button: the blocker opened, nothing fed (RB not tapped)", 0, s.sim.fired);
        assertEquals(DriverMapLogic.Gate.OPEN, s.logic.gate());
        s.sim.omega = Math.toRadians(400);                   // aim lost: the kicker stops in the same loop
        assertTrue(s.runUntil(1.0, () -> !s.logic.aimed()));
        assertEquals(0, s.out.kicker, 0);
        assertEquals(0, bad[0]);
        noViolations(s);
    }

    @Test
    public void rbAgainOrBStopsTheVolleyAndTheBlockerClosesSafely() {
        for (String stop : new String[]{"rb", "b"}) {
            DriverMapHarness s = new DriverMapHarness();
            s.preload(4);
            assertTrue(s.aimAndOpen(5));
            s.tap("rb");
            assertTrue(s.runUntil(5, () -> s.sim.fired >= 2 && s.out.indexer > 0));
            s.set(stop, true);
            s.step();
            int fired = s.sim.fired;
            assertFalse(s.logic.volley());
            assertEquals(0, s.out.kicker, 0);
            assertEquals(0, s.out.indexer, 0);
            assertTrue("never closes on the moving feed", s.out.blockerRetract);
            s.set(stop, false);
            assertTrue(stop, s.runUntil(2, () -> !s.out.blockerRetract));
            s.run(2.0);
            assertFalse(stop + ": stays closed (no auto reopen)", s.out.blockerRetract);
            assertTrue("at most the ball already on the coasting kicker", s.sim.fired <= fired + 1);
            assertTrue(s.logic.volleyEnd(), s.logic.volleyEnd().contains(stop.toUpperCase()));
            if (stop.equals("rb")) {
                assertTrue(s.warning("SHOOT ALL stopped"));
                s.tap("rb");                                 // a new tap reopens and shoots the rest
                assertTrue(s.gateLog.toString(), s.runUntil(10, () -> !s.logic.volley()));
                assertEquals(4, s.sim.fired);
            }
            noViolations(s);
        }
    }

    @Test
    public void theFeedPausesInEveryDipAndWhenTheAimIsLostThenResumes() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(4);
        assertTrue(s.aimAndOpen(5));
        s.tap("rb");
        int[] pauses = {0};
        boolean[] was = {false};
        assertTrue(s.runUntil(5, () -> {
            boolean feeding = s.out.indexer > 0;
            if (was[0] && !feeding && s.logic.gate() == DriverMapLogic.Gate.OPEN) {
                pauses[0]++;
            }
            was[0] = feeding;
            return s.sim.fired >= 2;
        }));
        assertTrue("paused after a ball (" + pauses[0] + ")", pauses[0] >= 1);
        s.sim.omega = Math.toRadians(400);                   // aim lost: paused, the blocker closes after the grace
        assertTrue(s.runUntil(1.0, () -> !s.logic.aimed()));
        assertEquals(0, s.out.indexer, 0);
        assertEquals(0, s.out.kicker, 0);
        assertTrue(s.runUntil(3, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        assertTrue("SHOOT ALL still on (paused)", s.logic.volley());
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("SHOOT ALL"));
        s.sim.omega = 0;
        s.sim.h = FieldConstants.start(FieldConstants.Alliance.RED).headingRad;
        assertTrue("resumes by itself " + s.gateLog, s.runUntil(10, () -> !s.logic.volley()));
        assertEquals(4, s.sim.fired);
        assertEquals("STACK EMPTY", s.logic.volleyEnd());
        noViolations(s);
    }

    @Test
    public void rbWithTheFlywheelOffStoresAndNeverOpensTheBlocker() {
        DriverMapHarness s = new DriverMapHarness();
        s.sim.balls.add(0.0);
        s.in.rb = true;                                      // aim off: store
        boolean[] open = {false};
        boolean[] fed = {false};
        s.runUntil(3, () -> {
            open[0] |= s.out.blockerRetract;
            fed[0] |= s.out.indexer > 0;
            return false;
        });
        assertTrue(fed[0]);
        assertFalse(open[0]);
        assertFalse(s.logic.volley());
        assertEquals(0, s.sim.fired);
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("tap RB = SHOOT ALL"));
        // aim on but no pose: the flywheel stays off, RB still only stores
        s.in.rb = false;
        s.sim.healthy = false;
        s.tap("x");
        s.tap("rb");
        s.run(2.0);
        assertFalse(s.logic.volley());
        assertFalse(s.out.blockerRetract);
        // review: a press made with the flywheel off stays a store through X - a volley needs a fresh press
        s.sim.healthy = true;
        s.tap("b");                                          // aim off
        s.run(0.5);
        s.in.rb = true;                                      // pressed with the flywheel off: stores
        s.step();
        assertFalse(s.logic.volley());
        s.tap("x");
        s.run(2.0);
        assertFalse("held store press + X: still no volley", s.logic.volley());
        assertEquals("nothing fed", 0, s.sim.fired);
        s.in.rb = false;
        s.step();
        assertFalse(s.logic.volley());
        s.tap("rb");                                         // a fresh press with the flywheel on
        assertTrue(s.logic.volley());
        assertTrue(s.gateLog.toString(), s.runUntil(10, () -> !s.logic.volley()));
        assertEquals(1, s.sim.fired);
        noViolations(s);
    }

    @Test
    public void aVolleyWaitingForTheGatesEndsAtItsAbsoluteDeadline() {
        DriverMapHarness s = new DriverMapHarness();
        s.logic.volleyMaxS = 2.0;
        s.preload(2);
        s.extra = i -> i.shooterReady = false;               // the gates never pass
        s.tap("x");
        s.tap("rb");
        assertTrue(s.logic.volley());
        double t0 = s.sim.t;
        assertTrue(s.runUntil(3, () -> !s.logic.volley()));
        assertEquals(2.0, s.sim.t - t0, 0.06);
        assertTrue(s.logic.volleyEnd(), s.logic.volleyEnd().startsWith("max time"));
        assertEquals(DriverMapLogic.Gate.CLOSED, s.logic.gate());
        assertEquals(0, s.sim.fired);
        noViolations(s);
    }

    @Test
    public void aHeldShootPressStoresWhileItWaitsButNeverAfterItsDeadline() {
        DriverMapHarness s = new DriverMapHarness();
        s.logic.volleyMaxS = 1.5;
        s.sim.balls.add(0.0);                                // a ball at the nip
        s.extra = i -> i.shooterReady = false;               // the gates never pass: the volley waits
        s.tap("x");
        s.in.rb = true;                                      // a SHOOT press, held
        s.step();
        assertTrue(s.logic.volley());
        // 8 Dec bug bash (BB01 F1): with aim on, RB held while the volley waits (blocker shut) stores
        assertTrue("stores while it waits", s.runUntil(1.0, () -> s.out.indexer > 0));
        assertEquals(DriverMapLogic.Gate.CLOSED, s.logic.gate());
        s.runUntil(2.0, () -> !s.logic.volley());
        assertFalse(s.logic.volley());
        for (int i = 0; i < 75; i++) {                       // 1.5 s beyond the deadline, still held: no store
            s.step();
            assertEquals("no store after the SHOOT press ended", 0, s.out.indexer, 0);
        }
        assertTrue(s.logic.volleyEnd(), s.logic.volleyEnd().startsWith("max time"));
        s.in.rb = false;
        s.tap("b");                                          // aim off
        s.in.rb = true;                                      // a fresh press with the flywheel off = store
        assertTrue(s.runUntil(1.0, () -> s.out.indexer > 0));
        noViolations(s);
    }

    @Test
    public void aFaultEndsTheVolleyAndClearingItNeverResumesIt() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(4);
        assertTrue(s.aimAndOpen(5));
        s.tap("rb");
        assertTrue(s.runUntil(5, () -> s.sim.fired >= 1));
        s.sim.turretFault = org.firstinspires.ftc.teamcode.lr1.logic.TurretGuard.Fault.CURRENT;
        s.step();
        assertFalse("the fault ENDS the volley", s.logic.volley());
        assertTrue(s.logic.volleyEnd(), s.logic.volleyEnd().startsWith("fault"));
        assertTrue(s.runUntil(2, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        s.run(2.0);
        int fired = s.sim.fired;
        s.tap("y");                                          // clears the turret CURRENT fault
        assertEquals(1, s.turretClears);
        boolean[] fed = {false};
        s.runUntil(4, () -> {
            fed[0] |= s.out.indexer > 0 || s.out.blockerRetract;
            return false;
        });
        assertFalse("no reopen / feed after Y without a fresh RB tap", fed[0]);
        assertEquals(fired, s.sim.fired);
        s.tap("rb");                                         // a fresh tap shoots the rest
        assertTrue(s.gateLog.toString(), s.runUntil(10, () -> !s.logic.volley()));
        assertEquals(4, s.sim.fired);
        noViolations(s);
    }

    @Test
    public void noFeedWhileTheScoopSwings() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(3);
        s.tap("a");                                          // scoop OUT (blocker closed)
        s.tap("x");
        s.tap("rb");
        assertTrue(s.logic.volley());
        for (int i = 0; i < 20 && s.logic.scoop.moving(); i++) {
            s.step();
            assertFalse(s.out.blockerRetract);
            assertEquals(0, s.out.kicker, 0);
            assertEquals(0, s.out.indexer, 0);
        }
        assertTrue(s.runUntil(10, () -> !s.logic.volley()));
        assertEquals(3, s.sim.fired);
        noViolations(s);
    }

    @Test
    public void timeoutsEndTheVolley() {
        // the hard cap
        DriverMapHarness s = new DriverMapHarness();
        s.logic.volleyMaxS = 1.2;
        s.preload(4);
        s.tap("x");
        s.tap("rb");
        assertTrue(s.runUntil(6, () -> !s.logic.volley()));
        assertTrue(s.logic.volleyEnd(), s.logic.volleyEnd().startsWith("max time"));
        assertTrue(s.sim.fired < 4);
        assertTrue(s.runUntil(2, () -> s.logic.gate() == DriverMapLogic.Gate.CLOSED));
        s.run(1.5);
        assertEquals("stays closed", DriverMapLogic.Gate.CLOSED, s.logic.gate());
        noViolations(s);

        // a jammed stack: FEED STUCK ends it (fault)
        DriverMapHarness j = new DriverMapHarness();
        j.preload(4);
        assertTrue(j.aimAndOpen(5));
        j.sim.idxForwardLimit = j.sim.idxTicks;              // nothing can move forward
        j.tap("rb");
        assertTrue(j.runUntil(5, () -> !j.logic.volley()));
        assertEquals("blocker fault", j.logic.volleyEnd());
        assertTrue(j.logic.gateFault(), j.logic.gateFault().startsWith("FEED STUCK"));
        noViolations(j);
    }
}
