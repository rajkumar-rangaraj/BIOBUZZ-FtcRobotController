package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.junit.Test;

/**
 * 13 Dec OPEN QUESTION pinned: HOME = FRONT (-90..+90) with the SHIPPED, physical LOAD RANGE 90..270 (BioBuzzBot2
 * DESIGN.md: near turret 0 the kicker over-squeezes the ball on the last indexer Gecko 32). The RED / BLUE TeleOp then
 * never pushes a ball into the turret: RB does not store, SHOOT ALL never opens. If the coach approves a front hand-off
 * (LR1Config.TURRET_LOAD_CENTER_DEG = 0 after the bench test) the same start works ({@link FrontLoad}).
 */
public class LoadRangeHomeFrontTest {
    @Test
    public void theInitWarningKnowsWhenTheLoadRangeIsUnreachable() {
        assertFalse("shipped 90..270 vs -90..+90", new TeleOpConfig().loadRangeReachable());
        assertTrue(FrontLoad.cfg().loadRangeReachable());
    }

    @Test
    public void onTheMarkTheShippedLoadRangeRefusesToStore() {
        DriverMapHarness s = new DriverMapHarness().shippedLoadRange();
        assertEquals(TurretMath.MARK_DEG, s.sim.turretDeg, 1e-9);
        s.sim.balls.add(0.0);
        s.in.rb = true;
        s.run(0.3);
        assertEquals("indexer holds", 0, s.out.indexer, 1e-9);
        assertTrue(s.logic.lastButton(), s.logic.lastButton().contains("turret outside 90..270"));
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    @Test
    public void fromTheNewStartTheShippedLoadRangeNeverOpensTheBlocker() {
        DriverMapHarness s = new DriverMapHarness().shippedLoadRange();
        s.preload(4);
        s.tap("x");
        s.run(4.0);
        assertTrue("the CELL is inside the turret range", s.logic.solver.turretInRange);
        assertTrue(s.out.warnings.toString(), s.warning("outside 90..270"));
        assertFalse(s.logic.gate() == DriverMapLogic.Gate.OPEN);
        assertEquals(0, s.sim.fired);
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    @Test
    public void withAFrontHandOffTheSameStartAimsAtTurretZeroAndShoots() {
        DriverMapHarness s = new DriverMapHarness();       // FrontLoad
        s.preload(4);
        s.tap("x");
        assertEquals("the CELL is straight over the intake", 0, s.logic.solver.turretWantedDeg, 1.5);
        s.in.rb = true;
        s.step();
        s.in.rb = false;
        assertTrue("SHOOT ALL fires", s.runUntil(6, () -> s.sim.fired >= 1));
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }
}
