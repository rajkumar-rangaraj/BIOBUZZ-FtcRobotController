package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.logic.BlockerSequence;
import org.firstinspires.ftc.teamcode.lr1.logic.G407Counter;
import org.firstinspires.ftc.teamcode.lr1.logic.MecanumMix;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretGuard;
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

    private static void tap(SimHarness s, String button) {
        set(s, button, true);
        s.step();
        set(s, button, false);
        s.step();
    }

    private static void set(SimHarness s, String button, boolean v) {
        switch (button) {
            case "a": s.in.a = v; break;
            case "b": s.in.b = v; break;
            case "x": s.in.x = v; break;
            case "y": s.in.y = v; break;
            case "start": s.in.start = v; break;
            default: throw new IllegalArgumentException(button);
        }
    }

    @Test
    public void poseResetNeedsAOneAndAHalfSecondHoldWithTheRobotStill() {
        SimHarness s = new SimHarness();
        s.step();
        s.sim.x += 30;                                       // drifted pose
        s.in.l3 = true;
        s.in.r3 = true;
        s.run(1.0);
        assertEquals(0, s.poseResets);
        s.run(0.6);
        assertEquals(1, s.poseResets);
        s.run(1.0);                                          // still held: only once
        assertEquals(1, s.poseResets);
        assertEquals(FieldConstants.start(FieldConstants.Alliance.RED).x, s.sim.x, 1e-9);
        s.in.l3 = s.in.r3 = false;
        s.run(0.1);
        s.sim.vx = 6;                                        // robot moving: no reset
        s.in.l3 = s.in.r3 = true;
        s.run(2.0);
        assertEquals(1, s.poseResets);
        s.sim.vx = 0;
        s.in.l3 = s.in.r3 = false;
        s.run(0.1);
        s.in.l3 = s.in.r3 = true;
        s.in.ly = -0.5;                                      // driving with the stick: no reset
        s.run(2.0);
        assertEquals(1, s.poseResets);
    }

    @Test
    public void l3OnlyOffsetsTheDriveFrameAndNeverTouchesThePose() {
        SimHarness s = new SimHarness(new TeleOpConfig(), FieldConstants.Alliance.BLUE);
        double h = s.sim.h;
        s.step();
        s.in.l3 = true;
        s.run(0.6);
        s.in.l3 = false;
        s.step();
        assertEquals(h, s.sim.h, 0);                         // the localizer heading is untouched
        assertEquals(0, s.poseResets);
        assertEquals(h - Math.PI, s.logic.driveOffsetRad(), 1e-9);
        s.in.ly = -1;                                        // stick away from the driver = where the front points
        s.step();
        assertEquals(MecanumMix.mix(1, 0, 0)[0], s.out.drive[MecanumMix.FL], 1e-9);
    }

    @Test
    public void lostPoseDrivesRobotCentricWithoutAutoAimOrShooting() {
        SimHarness s = new SimHarness();
        s.preload(4);
        s.sim.h = Math.PI / 2;
        s.run(0.5);
        s.in.ly = -1;
        s.step();
        assertTrue(s.out.fieldCentric);
        s.sim.healthy = false;
        s.in.ly = -1;
        s.in.rt = 1;
        s.run(2.0);
        assertFalse(s.out.fieldCentric);
        assertEquals(MecanumMix.mix(1, 0, 0)[0], s.out.drive[MecanumMix.FL], 1e-9);
        assertTrue(s.rumbles > 0);
        assertTrue(anyWarning(s.out, "POSE UNHEALTHY"));
        assertEquals("no auto-aim", 0.0, s.out.turretPower, 0);
        assertEquals(0, s.sim.fired);
        assertTrue(s.logic.interlock().contains("pose"));
    }

    @Test
    public void manualFallbackOnlyWhenEnabled() {
        TeleOpConfig cfg = new TeleOpConfig();
        assertFalse("default OFF", cfg.manualFallbackEnabled);
        cfg.manualFallbackEnabled = true;
        SimHarness s = new SimHarness(cfg, FieldConstants.Alliance.RED);
        s.sim.healthy = false;
        s.run(0.5);
        assertEquals(TurretMath.MARK_DEG, s.logic.turretTargetDeg(), 1e-9);
    }

    @Test
    public void poseHealthChangeStopsTheVolleyAndNeedsAFreshPress() {
        SimHarness s = new SimHarness();
        s.preload(4);
        s.in.rt = 1;
        s.runUntil(4, () -> s.sim.fired >= 1);
        assertEquals(1, s.sim.fired);
        s.sim.healthy = false;
        s.step();
        s.sim.healthy = true;
        s.run(3.0);                                          // RT still held: nothing more
        assertEquals(1, s.sim.fired);
        assertEquals(BlockerSequence.State.BLOCKED, s.logic.shoot.seq.state());
        s.in.rt = 0;
        s.step();
        s.in.rt = 1;
        s.runUntil(5, () -> s.sim.fired == 4);
        assertEquals(4, s.sim.fired);
    }

    @Test
    public void targetToggleRumblesShowsAndStopsTheVolley() {
        SimHarness s = new SimHarness();
        s.preload(4);
        s.in.rt = 1;
        s.runUntil(4, () -> s.sim.fired >= 1);
        int rumbles = s.rumbles;
        tap(s, "x");
        assertTrue(s.rumbles > rumbles);
        assertEquals(FieldConstants.Cell.REAR, s.logic.cell());
        assertTrue(anyWarning(s.out, "TARGET NOW: REAR"));
        s.run(2.0);
        assertEquals("no silent shots at the new target", 1, s.sim.fired);
    }

    @Test
    public void targetOutOfTurretRangeWarnsRumblesAndNeverFeeds() {
        SimHarness s = new SimHarness();
        s.preload(4);
        s.run(1.0);
        int before = s.rumbles;
        FieldConstants.Pose c = FieldConstants.cell(FieldConstants.Alliance.RED, FieldConstants.Cell.AUDIENCE);
        s.sim.h = Math.atan2(c.y - s.sim.y, c.x - s.sim.x) + Math.PI;   // back to the CELL: turret 180
        s.in.rt = 1;
        s.run(3.0);
        assertTrue(s.rumbles > before);
        assertTrue(anyWarning(s.out, "OUT OF TURRET RANGE"));
        assertEquals(0, s.sim.fired);
        assertTrue(s.sim.violations.toString(), s.sim.violations.isEmpty());
    }

    @Test
    public void g407AtFourStopsTheRollersAndSingleModeCapsTheDrive() {
        SimHarness s = new SimHarness();
        s.preload(4);
        s.in.lt = 1;
        s.run(1.0);
        assertTrue(s.out.rollers <= 0);
        assertEquals(G407Counter.Mode.FULL, s.logic.intake.g407.mode());
        s.logic.intake.setHeld(2);                           // SINGLE while intaking: 0.3 m/s cap
        s.in.ly = -1;
        s.step();
        assertEquals(new TeleOpConfig().singleModeDriveScale, Math.abs(s.out.drive[MecanumMix.FL]), 1e-9);
        s.in.lt = 0;
        s.step();
        assertEquals(1.0, Math.abs(s.out.drive[MecanumMix.FL]), 1e-9);
    }

    @Test
    public void reZeroIsATapThenAStillYHoldAndNeverPowersTheTurret() {
        SimHarness s = new SimHarness();
        s.step();
        tap(s, "start");
        assertTrue(s.logic.turretLimp());
        assertTrue(s.out.turretLimp);
        assertEquals(0.0, s.out.turretPower, 0);
        s.in.y = true;
        s.run(1.0);
        assertEquals(0, s.zeroes);
        s.run(0.6);
        assertEquals(1, s.zeroes);
        assertFalse(s.out.turretLimp);
        s.in.y = false;
        s.step();
        // an implausible "mark" (old zero says 120 deg) is refused
        tap(s, "start");
        s.sim.turretDeg = 120;
        s.in.y = true;
        s.run(2.0);
        assertEquals(1, s.zeroes);
        s.in.y = false;
        tap(s, "b");
        assertFalse(s.logic.turretLimp());
    }

    @Test
    public void bClearsATurretCurrentFaultTwiceWithATrustedZeroThenPitOnly() {
        SimHarness s = new SimHarness();
        s.step();
        for (int i = 0; i < 2; i++) {
            s.sim.turretFault = TurretGuard.Fault.CURRENT;
            s.step();
            assertTrue(anyWarning(s.out, (2 - i) + " left"));
            tap(s, "b");
            assertEquals(i + 1, s.turretClears);
            s.run(2.1);                                      // B at most every 2 s
        }
        assertEquals(0, s.logic.turretClear.remaining());
        s.sim.turretFault = TurretGuard.Fault.CURRENT;
        tap(s, "b");
        assertEquals(2, s.turretClears);
        assertTrue(anyWarning(s.out, "clears used - pit only"));
    }

    @Test
    public void bNeverClearsCurrentWithAnUntrustedZeroNorEncoderLimitJump() {
        SimHarness s = new SimHarness();
        s.step();
        s.sim.turretFault = TurretGuard.Fault.CURRENT;
        s.sim.turretZeroTrusted = false;
        tap(s, "b");
        assertEquals(0, s.turretClears);
        assertTrue(anyWarning(s.out, "not trusted"));
        s.sim.turretZeroTrusted = true;
        for (TurretGuard.Fault f : new TurretGuard.Fault[]{TurretGuard.Fault.ENCODER, TurretGuard.Fault.LIMIT,
                TurretGuard.Fault.JUMP}) {
            s.run(2.1);
            s.sim.turretFault = f;
            tap(s, "b");
            assertEquals(f.toString(), 0, s.turretClears);
            assertTrue(anyWarning(s.out, "pit only"));
        }
        assertEquals(2, s.logic.turretClear.remaining());
    }

    @Test
    public void reZeroAfterAJumpSkipsThePlausibilityCheckAndARefusalIsShown() {
        SimHarness s = new SimHarness();
        s.step();
        tap(s, "start");
        s.sim.turretDeg = 120;                               // the old zero says 120 deg: implausible
        s.in.y = true;
        s.step();
        assertTrue(anyWarning(s.out, "RE-ZERO REFUSED: the old zero says 120"));
        s.run(2.0);
        assertEquals(0, s.zeroes);
        s.in.y = false;
        s.step();
        s.sim.turretFault = TurretGuard.Fault.JUMP;          // encoder untrusted: the old angle means nothing
        s.in.y = true;
        s.step();
        assertFalse(anyWarning(s.out, "RE-ZERO REFUSED"));
        s.run(1.6);
        assertEquals(1, s.zeroes);
        s.in.y = false;
        s.step();
        tap(s, "start");
        s.sim.turretRate = 30;                               // turret still turning by hand
        s.in.y = true;
        s.step();
        assertTrue(anyWarning(s.out, "RE-ZERO REFUSED: turret moving"));
    }

    @Test
    public void reZeroAfterAnEncoderFaultSkipsThePlausibilityCheck() {
        SimHarness s = new SimHarness();
        s.step();
        tap(s, "start");
        s.sim.turretFault = TurretGuard.Fault.ENCODER;       // round 2 N1: it may have turned without counting
        s.sim.turretDeg = 120;
        s.in.y = true;
        s.step();
        assertFalse(anyWarning(s.out, "RE-ZERO REFUSED"));
        s.run(1.6);
        assertEquals(1, s.zeroes);
    }

    @Test
    public void aTurretClearTheOpModeRefusedIsNotCounted() {
        SimHarness s = new SimHarness();
        s.step();
        s.sim.turretFault = TurretGuard.Fault.CURRENT;
        tap(s, "b");
        assertEquals(1, s.logic.turretClear.remaining());
        s.logic.turretClearFailed();
        assertEquals(2, s.logic.turretClear.remaining());
    }

    @Test
    public void startHeldWithAnotherButtonIsNotATapAndBlocksThatButton() {
        SimHarness s = new SimHarness();
        boolean prespin = s.logic.prespin();
        s.in.start = true;
        s.step();
        s.in.a = true;                                       // START + A = Driver Station gamepad chord
        s.step();
        s.in.a = false;
        s.step();
        s.in.start = false;
        s.step();
        assertFalse(s.logic.turretLimp());
        assertEquals(prespin, s.logic.prespin());
    }

    @Test
    public void buttonsHeldIntoStartNeedARelease() {
        SimHarness s = new SimHarness(new TeleOpConfig(), FieldConstants.Alliance.RED, false);
        s.preload(4);
        s.in.a = true;
        s.in.l3 = true;
        s.in.r3 = true;
        s.in.rt = 1;                                         // review 2 #5: RT held into START
        s.in.lt = 1;
        s.run(2.0);
        assertFalse(s.logic.prespin());
        assertEquals(0, s.poseResets);
        assertEquals("no volley armed by a held RT", BlockerSequence.State.BLOCKED, s.logic.shoot.seq.state());
        assertEquals("no spin-up either", 0.0, s.out.shooterRpm, 0);
        assertEquals(0.0, Math.max(0, s.out.rollers), 0);
        s.in.a = false;
        s.in.l3 = s.in.r3 = false;
        s.in.rt = 0;
        s.in.lt = 0;
        s.step();
        tap(s, "a");
        assertTrue(s.logic.prespin());
        s.in.rt = 1;
        s.step();
        assertEquals(BlockerSequence.State.BACK_OFF, s.logic.shoot.seq.state());
    }

    @Test
    public void scoopWithoutAPoseUsesTheMeasuredVelocityOrHalfASecondOfIdleSticks() {
        SimHarness s = new SimHarness();
        s.sim.healthy = false;
        s.sim.vx = 10;                                       // pose unhealthy but the Pinpoint says: moving
        tap(s, "y");
        tap(s, "y");
        assertTrue(s.logic.scoop.refused().contains("stop the robot"));
        s.sim.vx = Double.NaN;                               // no velocity at all: sticks idle for 0.5 s needed
        s.in.lx = 0.5;
        s.step();
        s.in.lx = 0;
        s.run(0.2);
        s.in.y = true;
        s.step();
        s.in.y = false;
        s.step();
        s.in.y = true;
        s.step();
        s.in.y = false;
        assertTrue("idle only 0.3 s", s.logic.scoop.refused().contains("stop the robot"));
        s.run(0.5);
        tap(s, "y");
        tap(s, "y");
        assertTrue(s.logic.scoop.moving());
    }

    @Test
    public void faultClearIsRateLimitedAndNotWhileIntaking() {
        SimHarness s = new SimHarness();
        int clears = 0;
        for (int i = 0; i < 3; i++) {
            s.in.b = true;
            s.step();
            clears += s.out.clearFaults ? 1 : 0;
            s.in.b = false;
            s.run(0.3);
        }
        assertEquals(1, clears);
        s.run(2.0);
        s.in.lt = 1;
        s.in.b = true;
        s.step();
        assertFalse(s.out.clearFaults);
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
    public void prespinOffByDefaultTrimAndFlywheelHysteresis() {
        SimHarness s = new SimHarness();
        s.step();
        assertEquals(0.0, s.out.shooterRpm, 0);
        tap(s, "a");
        assertTrue(s.out.shooterRpm > 0);
        double rpm = s.out.shooterRpm;
        s.sim.y += 0.5;                                      // half an inch: the table moves by a few RPM only
        s.run(0.2);
        assertEquals(rpm, s.out.shooterRpm, 0);
        s.in.right = true;
        s.step();
        s.in.right = false;
        s.step();
        assertEquals(1.0, s.logic.trimDeg(), 1e-9);
    }

    @Test
    public void intakeNeverPullsInOutsideTheLoadRange() {
        SimHarness s = new SimHarness();
        s.sim.turretZeroed = false;                          // turret angle unknown = not in the LOAD RANGE
        s.in.lt = 1;
        s.run(1.0);
        assertTrue(s.out.rollers <= 0);
        assertEquals(0.0, s.out.indexer, 0);
    }

    @Test
    public void aBigGripStepAtHeldThreeIsTwoBallsAndRejected() {
        TeleOpConfig cfg = new TeleOpConfig();
        IntakeControl ic = new IntakeControl(cfg);
        ic.setHeld(3);
        double t = 0;
        // rollers IN (held 3 = SINGLE, 0.4), then a 1.0 A step with a 15 % speed dip = two balls side by side
        for (int i = 0; i < 10; i++, t += 0.02) {
            ic.update(t, true, false, true, true, 0, 0, Double.NaN, 0, 0.5, 1100);
        }
        assertTrue(ic.rollerPower() > 0);
        for (int i = 0; i < 6; i++, t += 0.02) {
            ic.update(t, true, false, true, true, 0, 0, Double.NaN, 0, 1.5, 900);
        }
        assertEquals(-1.0, ic.rollerPower(), 1e-9);
        assertTrue(ic.gripActive(t));
    }

    @Test
    public void noFeedWhileTheScoopMoves() {
        SimHarness s = new SimHarness();
        s.preload(0);
        s.step();
        tap(s, "y");
        s.in.y = true;                                       // double press: UNKNOWN -> STOW
        s.step();
        s.in.y = false;
        s.step();
        assertTrue(s.logic.scoop.moving());
        assertTrue(s.logic.interlock(), s.logic.interlock().contains("scoop"));
    }

    @Test
    public void intakeShowsThatTheTurretIsHeldOffTheHive() {
        SimHarness s = new SimHarness().shippedLoadRange();
        s.step();
        // turn the robot so the CELL is at turret ~60 deg: outside the SHIPPED LOAD RANGE (90..270)
        FieldConstants.Pose c = FieldConstants.cell(FieldConstants.Alliance.RED, FieldConstants.Cell.AUDIENCE);
        s.sim.h = Math.atan2(c.y - s.sim.y, c.x - s.sim.x) - Math.toRadians(60);
        s.in.lt = 1;
        s.run(0.5);
        assertTrue(anyWarning(s.out, "NOT on the HIVE"));
    }
}