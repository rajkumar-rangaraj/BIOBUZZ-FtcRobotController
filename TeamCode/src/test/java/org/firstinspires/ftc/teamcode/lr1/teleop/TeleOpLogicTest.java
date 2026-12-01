package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.logic.G407Counter;
import org.firstinspires.ftc.teamcode.lr1.logic.MecanumMix;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.junit.Test;

public class TeleOpLogicTest {
    private static boolean anyWarning(TeleOpLogic.Outputs o, String part) {
        for (String w : o.warnings) {
            if (w.contains(part)) {
                return true;
            }
        }
        return false;
    }

    @Test
    public void holdL3AndR3ResetsThePoseToTheStartOnce() {
        SimHarness s = new SimHarness();
        s.sim.x += 30;                                       // the pose drifted / robot carried back to the mark
        s.in.l3 = true;
        s.in.r3 = true;
        s.run(0.3);
        assertEquals(0, s.poseResets);
        s.run(0.4);
        assertEquals(1, s.poseResets);
        s.run(1.0);                                          // still held: only once
        assertEquals(1, s.poseResets);
        assertEquals(0, s.headingResets);                    // the chord is not a heading reset
        assertEquals(FieldConstants.start(FieldConstants.Alliance.RED).x, s.sim.x, 1e-9);
        s.in.l3 = false;
        s.in.r3 = false;
        s.run(0.1);
        s.in.l3 = true;
        s.in.r3 = true;
        s.run(0.6);
        assertEquals(2, s.poseResets);
    }

    @Test
    public void holdL3ResetsTheHeadingToDriverForward() {
        SimHarness s = new SimHarness(new TeleOpConfig(), FieldConstants.Alliance.BLUE);
        s.in.l3 = true;
        s.run(0.6);
        assertEquals(1, s.headingResets);
        assertEquals(Math.PI, s.sim.h, 1e-9);
        assertEquals(0, s.poseResets);
    }

    @Test
    public void unhealthyPoseDrivesRobotCentricAndAimsStraightBack() {
        SimHarness s = new SimHarness();
        s.sim.h = Math.PI / 2;
        s.run(0.5);
        s.in.ly = -1;                                        // full stick away from the driver
        s.step();
        assertTrue(s.out.fieldCentric);
        assertEquals("field-centric: robot turned left slides right", MecanumMix.mix(0, -1, 0)[0],
                s.out.drive[MecanumMix.FL], 1e-9);
        s.sim.healthy = false;
        s.step();
        assertFalse(s.out.fieldCentric);
        assertEquals(MecanumMix.mix(1, 0, 0)[0], s.out.drive[MecanumMix.FL], 1e-9);
        assertTrue(s.rumbles > 0);
        assertTrue(anyWarning(s.out, "POSE UNHEALTHY"));
        assertEquals(TurretMath.MARK_DEG, s.logic.turretTargetDeg(), 1e-9);
        s.in.ly = 0;
        s.in.back = true;                                    // BACK forces robot-centric even when healthy
        s.sim.healthy = true;
        s.step();
        assertFalse(s.out.fieldCentric);
    }

    @Test
    public void noManualFallbackMeansNoShootingWithoutAPose() {
        TeleOpConfig cfg = new TeleOpConfig();
        cfg.manualFallbackEnabled = false;
        SimHarness s = new SimHarness(cfg, FieldConstants.Alliance.RED);
        s.preload(4);
        s.sim.healthy = false;
        s.in.rt = 1;
        s.run(3.0);
        assertEquals(0, s.sim.fired);
        assertTrue(s.logic.interlock().contains("localization"));
        assertEquals(0.0, s.out.turretPower, 0);
    }

    @Test
    public void targetOutOfTurretRangeWarnsRumblesAndNeverFeeds() {
        SimHarness s = new SimHarness();
        s.preload(4);
        s.run(1.0);
        int before = s.rumbles;
        // turn the robot so the CELL is straight in front (turret 0 = dead zone)
        FieldConstants.Pose c = FieldConstants.cell(FieldConstants.Alliance.RED, FieldConstants.Cell.AUDIENCE);
        s.sim.h = Math.atan2(c.y - s.sim.y, c.x - s.sim.x);
        s.in.rt = 1;
        s.run(3.0);
        assertTrue(s.rumbles > before);
        assertTrue(anyWarning(s.out, "OUT OF TURRET RANGE"));
        assertEquals(0, s.sim.fired);
        assertTrue("the turret waits at a soft limit " + s.sim.turretDeg + " target " + s.logic.turretTargetDeg() + " wanted " + s.logic.solver.turretWantedDeg, Math.abs(s.sim.turretDeg - TurretMath.MIN_DEG) < 3
                || Math.abs(s.sim.turretDeg - TurretMath.MAX_DEG) < 3);
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    @Test
    public void g407AtFourStopsTheRollersAndDpadFixesTheCount() {
        SimHarness s = new SimHarness();
        s.preload(4);
        s.in.lt = 1;
        s.run(1.0);
        assertTrue(s.out.rollers <= 0);
        assertEquals(G407Counter.Mode.FULL, s.logic.intake.g407.mode());
        s.in.down = true;                                    // driver: "only 3"
        s.step();
        s.in.down = false;
        s.step();
        assertEquals(3, s.logic.held());
        s.in.up = true;
        s.step();
        s.in.up = false;
        s.step();
        assertEquals(4, s.logic.held());
    }

    @Test
    public void turretReZeroNeedsLimpThenAOneSecondHold() {
        SimHarness s = new SimHarness();
        s.in.start = true;
        s.step();                                            // START press: limp
        assertTrue(s.out.turretLimp);
        assertTrue(s.logic.interlock().contains("re-zero"));
        s.run(1.5);                                          // the same press held: not a zero
        assertEquals(0, s.zeroes);
        s.in.right = true;                                   // D-pad jogs the turret (no aim trim in this mode)
        s.step();
        assertTrue(s.out.turretJog > 0 && s.out.turretJog <= 0.15);
        assertEquals(0.0, s.logic.trimDeg(), 0);
        s.in.right = false;
        s.step();
        assertEquals(0.0, s.out.turretJog, 0);
        s.in.start = false;
        s.step();
        s.in.start = true;
        s.run(0.5);
        assertEquals(0, s.zeroes);
        s.run(0.6);
        assertEquals(1, s.zeroes);
        assertFalse(s.out.turretLimp);
        // B leaves the limp mode without a zero
        s.in.start = false;
        s.step();
        s.in.start = true;
        s.step();
        s.in.start = false;
        s.step();
        assertTrue(s.logic.turretLimp());
        s.in.b = true;
        s.step();
        assertFalse(s.logic.turretLimp());
        assertEquals(1, s.zeroes);
        assertFalse("that B press is not a fault clear", s.out.clearFaults);
    }

    @Test
    public void unzeroedTurretNeverMovesAndBlocksShooting() {
        SimHarness s = new SimHarness();
        s.sim.turretZeroed = false;
        s.preload(4);
        s.in.rt = 1;
        s.run(2.0);
        assertEquals(0.0, s.out.turretPower, 0);
        assertEquals(0, s.sim.fired);
        assertTrue(s.logic.interlock().contains("not zeroed"));
    }

    @Test
    public void nanInputsGiveFiniteCommands() {
        SimHarness s = new SimHarness();
        s.sim.x = Double.NaN;
        s.sim.vx = Double.NaN;
        s.in.lx = Double.NaN;
        s.in.rt = 1;
        s.run(1.0);
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
        for (double p : s.out.drive) {
            assertTrue(Double.isFinite(p));
        }
        assertTrue(Double.isFinite(s.out.shooterRpm));
    }

    @Test
    public void cellToggleTrimAndPrespin() {
        SimHarness s = new SimHarness();
        s.step();
        assertTrue(s.out.shooterRpm > 0);                    // pre-spin on by default
        s.in.a = true;
        s.step();
        s.in.a = false;
        s.step();
        assertEquals(0.0, s.out.shooterRpm, 0);
        s.in.x = true;
        s.step();
        assertEquals(FieldConstants.Cell.REAR, s.logic.cell());
        s.in.right = true;
        s.step();
        s.in.right = false;
        s.step();
        assertEquals(1.0, s.logic.trimDeg(), 1e-9);
    }

    @Test
    public void flywheelTargetDoesNotChaseSmallDistanceChanges() {
        SimHarness s = new SimHarness();
        s.run(0.5);
        double rpm = s.out.shooterRpm;
        s.sim.y += 0.5;                                      // half an inch: the table moves by a few RPM only
        s.run(0.2);
        assertEquals(rpm, s.out.shooterRpm, 0);
        assertTrue(s.out.shooterRpm > 0);
    }
}
