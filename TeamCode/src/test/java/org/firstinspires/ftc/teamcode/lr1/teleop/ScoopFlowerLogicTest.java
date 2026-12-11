package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.lr1.auto.FlowerCollect;
import org.firstinspires.ftc.teamcode.lr1.auto.FlowerSim;
import org.junit.Test;

/** "LR1 Scoop Flower" buttons: A auto collect, X manual collect, B cancel, sticks take over; never shoots */
public class ScoopFlowerLogicTest {
    private static final double DT = 0.02;

    static final class Rig {
        final ScoopFlowerLogic logic = new ScoopFlowerLogic(new TeleOpConfig());
        final TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
        final FlowerSim sim = new FlowerSim(new AutoField.Pose(10, 20, 30));   // the Pinpoint's own frame
        boolean pose = true;
        int deploys, stows;
        double maxDriveScoopDown = 0;

        ScoopFlowerLogic.Out step() {
            boolean down = logic.collect.active();
            ScoopFlowerLogic.Out o = logic.update(in, pose ? sim.pose() : null, false, false, 0, true, -1);
            assertEquals(0, o.kicker, 0);
            assertEquals(0, o.shooterRpm, 0);
            assertTrue(o.gateLocked);
            assertTrue(o.indexer >= 0 && o.indexer <= FlowerCollect.STORE_POWER);
            if (o.scoop == ScoopControl.Cmd.DEPLOY) {
                deploys++;
            } else if (o.scoop == ScoopControl.Cmd.STOW) {
                stows++;
            }
            if (down || logic.collect.active()) {
                for (double v : o.drive) {
                    maxDriveScoopDown = Math.max(maxDriveScoopDown, Math.abs(v));
                }
            }
            sim.drive(o.drive, DT);
            in.t += DT;
            return o;
        }

        void tap(Runnable press, Runnable release) {
            press.run();
            step();
            release.run();
            step();
        }

        void idle(double s) {
            for (double e = 0; e < s; e += DT) {
                step();
            }
        }
    }

    /** review 1 (GPT): the scoop is commanded UP on the first loop; no drive and no collect during its swing */
    @Test
    public void theScoopGoesUpAtPlayAndNothingDrivesMeanwhile() {
        Rig r = new Rig();
        r.in.ly = -1;
        r.in.a = false;
        ScoopFlowerLogic.Out o = r.step();
        assertEquals(1, r.stows);
        for (double v : o.drive) {
            assertEquals(0, v, 0);
        }
        r.in.ly = 0;
        r.tap(() -> r.in.a = true, () -> r.in.a = false);    // A during the swing: refused
        assertFalse(r.logic.collect.active());
        assertTrue(r.logic.lastButton(), r.logic.lastButton().contains("going UP"));
        r.idle(FlowerCollect.STOW_WAIT_S);
        r.in.ly = -1;
        o = r.step();
        assertTrue(o.drive[0] > 0.9);                        // then the driver drives normally
    }

    @Test
    public void aRunsTheWholeAutoCollectAtTheCurrentPose() {
        Rig r = new Rig();
        AutoField.Pose start = r.sim.pose();
        r.idle(0.8);
        r.tap(() -> r.in.a = true, () -> r.in.a = false);
        assertTrue(r.logic.collect.drives());
        r.idle(15);
        assertEquals(FlowerCollect.State.DONE, r.logic.collect.state());
        assertEquals(1, r.deploys);
        assertEquals(2, r.stows);                            // at PLAY + after the collect
        assertTrue(r.logic.lastButton(), r.logic.lastButton().contains("wiggle done"));
        assertTrue(r.sim.pose().distanceTo(start) < 1.0);
    }

    /** review 1 (Opus): a stick takeover at the FLOWER hands over the drive with the scoop DOWN (limp); it lifts once
     *  the driver has backed away and stopped */
    @Test
    public void aStickTakeoverAtTheFlowerLeavesTheScoopDownUntilTheDriverBacksAway() {
        Rig r = new Rig();
        r.idle(0.8);
        AutoField.Pose station = r.sim.pose();
        r.tap(() -> r.in.a = true, () -> r.in.a = false);
        while (r.logic.collect.state() != FlowerCollect.State.WIGGLE_IN && r.in.t < 10) {
            r.step();
        }
        r.in.ly = 0.8;                                        // pull back
        ScoopFlowerLogic.Out o = r.step();
        assertTrue(r.logic.collect.clearWait());
        assertEquals(ScoopControl.Cmd.PWM_OFF, o.scoop);
        assertEquals(0, o.rollers, 0);
        assertTrue(r.logic.lastButton(), r.logic.lastButton().contains("SCOOP DOWN"));
        int stowsBefore = r.stows;
        // the driver drives back (slow: the scoop is down); no stow while still near the FLOWER or moving
        while (r.logic.collect.clearWait() && r.in.t < 20) {
            r.step();
            if (r.logic.collect.clearWait()) {
                assertEquals(stowsBefore, r.stows);
            }
            double along = along(station, r.sim.pose());
            if (along < -3) {
                r.in.ly = 0;                                 // backed away: stop
            }
        }
        assertEquals(stowsBefore + 1, r.stows);
        assertTrue("stowed clear of the FLOWER", along(station, r.sim.pose())
                <= org.firstinspires.ftc.teamcode.lr1.auto.FlowerPlan.APPROACH_TO_CONTACT_IN - FlowerCollect.STOW_CLEAR_IN);
        assertTrue(r.maxDriveScoopDown <= new TeleOpConfig().slowScale + 1e-9);
    }

    @Test
    public void xIsAManualCollectWithASlowDriverDriveAndXAgainLiftsWhenClear() {
        Rig r = new Rig();
        r.idle(0.8);
        r.tap(() -> r.in.x = true, () -> r.in.x = false);
        r.idle(1.0);
        assertEquals(FlowerCollect.State.HOLD, r.logic.collect.state());
        r.in.ly = -1;
        ScoopFlowerLogic.Out o = r.step();
        assertEquals(FlowerCollect.COLLECTOR_POWER, o.rollers, 0);
        assertEquals(new TeleOpConfig().slowScale, o.drive[0], 1e-9);   // full stick = slow while the scoop is down
        assertTrue(r.logic.collect.active());                // sticks never cancel a manual collect
        r.in.ly = 0;
        r.tap(() -> r.in.x = true, () -> r.in.x = false);    // X: stop - the scoop stays down (may be at a FLOWER)
        assertTrue(r.logic.collect.clearWait());
        int stows = r.stows;
        r.idle(1.0);
        assertEquals(stows, r.stows);
        r.tap(() -> r.in.x = true, () -> r.in.x = false);    // X again: lift now
        r.idle(1.0);
        assertFalse(r.logic.collect.active());
        assertEquals(stows + 1, r.stows);
    }

    /** review 1 (GPT): D-pad (0.85) + L3 with the scoop down is capped like the sticks */
    @Test
    public void theScoopDownCapAppliesToEveryDriveInput() {
        Rig r = new Rig();
        r.idle(0.8);
        r.tap(() -> r.in.x = true, () -> r.in.x = false);
        r.idle(1.0);
        r.in.up = true;
        r.in.l3 = true;
        r.in.rx = 1;
        for (int i = 0; i < 20; i++) {
            r.step();
        }
        r.in.up = false;
        r.in.rx = 0;
        r.in.lx = 1;
        r.in.ly = -1;
        for (int i = 0; i < 20; i++) {
            r.step();
        }
        assertTrue("max " + r.maxDriveScoopDown, r.maxDriveScoopDown <= new TeleOpConfig().slowScale + 1e-9);
        assertTrue(r.maxDriveScoopDown > 0.3);
    }

    @Test
    public void bCancelsAndANeedsAPose() {
        Rig r = new Rig();
        r.pose = false;
        r.idle(0.8);
        r.tap(() -> r.in.a = true, () -> r.in.a = false);
        assertFalse(r.logic.collect.active());
        assertTrue(r.logic.lastButton(), r.logic.lastButton().contains("no Pinpoint"));
        r.tap(() -> r.in.x = true, () -> r.in.x = false);    // X works without a pose
        r.idle(1.0);
        assertEquals(FlowerCollect.State.HOLD, r.logic.collect.state());
        r.tap(() -> r.in.b = true, () -> r.in.b = false);    // B: stop, scoop left down (no pose: never "clear")
        r.idle(2.0);
        assertTrue(r.logic.collect.clearWait());
        r.tap(() -> r.in.b = true, () -> r.in.b = false);    // B again: lift
        r.idle(1.0);
        assertFalse(r.logic.collect.active());
        assertEquals(2, r.stows);
    }

    @Test
    public void aButtonHeldFromInitIsNoPress() {
        Rig r = new Rig();
        r.in.a = true;
        r.idle(1.0);
        assertFalse(r.logic.collect.active());
    }

    @Test
    public void theOpModeIsInGroupLr1() {
        TeleOp t = LR1ScoopFlower.class.getAnnotation(TeleOp.class);
        assertEquals("LR1 Scoop Flower", t.name());
        assertEquals("LR1", t.group());
    }

    private static double along(AutoField.Pose ref, AutoField.Pose p) {
        double h = Math.toRadians(ref.headingDeg);
        return (p.x - ref.x) * Math.cos(h) + (p.y - ref.y) * Math.sin(h);
    }
}
