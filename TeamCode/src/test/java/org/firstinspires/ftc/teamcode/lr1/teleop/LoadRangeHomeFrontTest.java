package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.junit.Test;

/**
 * 13 Dec: HOME = FRONT (-90..+90) with the LOAD RANGE around the front (the coach confirmed on 11 Dec the front
 * hand-off is tested): from the new start the RED / BLUE TeleOp stores on the mark and SHOOT ALL fires with the turret
 * at ~0. With a load range that excludes the turret (the old rear 90..270) the same start refuses both.
 */
public class LoadRangeHomeFrontTest {
    @Test
    public void theShippedLoadRangeCoversTheWholeTurretRange() {
        TeleOpConfig cfg = new TeleOpConfig();
        for (double d = TurretMath.MIN_DEG; d <= TurretMath.MAX_DEG; d += 0.5) {
            assertTrue("loadable at " + d, cfg.inLoadRange(d));
        }
        assertFalse(cfg.inLoadRange(180));
    }

    @Test
    public void onTheMarkRbStores() {
        DriverMapHarness s = new DriverMapHarness();
        assertEquals(TurretMath.MARK_DEG, s.sim.turretDeg, 1e-9);
        s.sim.balls.add(0.0);
        s.in.rb = true;
        s.step();
        assertTrue("indexer IN", s.out.indexer > 0);
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    @Test
    public void fromTheNewStartTheSameStartAimsAtTurretZeroAndShoots() {
        DriverMapHarness s = new DriverMapHarness();
        s.preload(4);
        s.tap("x");
        assertEquals("the CELL is straight over the intake", 0, s.logic.solver.turretWantedDeg, 1.5);
        s.in.rb = true;
        s.step();
        s.in.rb = false;
        assertTrue("SHOOT ALL fires", s.runUntil(6, () -> s.sim.fired >= 1));
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    @Test
    public void withARearOnlyLoadRangeTheSameStartRefusesToStoreAndToOpen() {
        DriverMapHarness s = new DriverMapHarness().rearLoadRange();
        s.sim.balls.add(0.0);
        s.in.rb = true;
        s.run(0.3);
        assertEquals("indexer holds", 0, s.out.indexer, 1e-9);
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("turret outside 90..270"));
        s.in.rb = false;
        s.preload(3);
        s.tap("x");
        s.run(4.0);
        assertTrue(s.out.warnings.toString(), s.warning("outside 90..270"));
        assertFalse(s.logic.gate() == DriverMapLogic.Gate.OPEN);
        assertEquals(0, s.sim.fired);
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }
}