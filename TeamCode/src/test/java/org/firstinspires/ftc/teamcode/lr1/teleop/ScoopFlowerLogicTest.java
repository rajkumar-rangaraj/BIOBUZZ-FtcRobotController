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

        ScoopFlowerLogic.Out step() {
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

    @Test
    public void aRunsTheWholeAutoCollectAtTheCurrentPose() {
        Rig r = new Rig();
        AutoField.Pose start = r.sim.pose();
        r.idle(0.5);
        r.tap(() -> r.in.a = true, () -> r.in.a = false);
        assertTrue(r.logic.collect.drives());
        r.idle(15);
        assertEquals(FlowerCollect.State.DONE, r.logic.collect.state());
        assertEquals(1, r.deploys);
        assertEquals(1, r.stows);
        assertTrue(r.logic.lastButton(), r.logic.lastButton().contains("wiggle done"));
        assertTrue(r.sim.pose().distanceTo(start) < 1.0);
    }

    @Test
    public void aStickCancelsTheAutoCollectAndTheDriverGetsTheRobotBackAfterTheStow() {
        Rig r = new Rig();
        r.idle(0.5);
        r.tap(() -> r.in.a = true, () -> r.in.a = false);
        r.idle(1.5);                                         // down, creeping in
        assertTrue(r.logic.collect.drives());
        r.in.ly = -0.8;
        ScoopFlowerLogic.Out o = r.step();
        assertEquals(FlowerCollect.State.STOW, r.logic.collect.state());
        assertEquals(0, o.rollers, 0);
        for (double v : o.drive) {
            assertEquals(0, v, 0);                           // held still while the scoop lifts
        }
        r.idle(FlowerCollect.STOW_WAIT_S + 0.1);
        o = r.step();
        assertFalse(r.logic.collect.active());
        assertTrue("driver drives again", o.drive[0] > 0.5);
        assertEquals(1, r.stows);
    }

    @Test
    public void xIsAManualCollectWithASlowDriverDriveAndXAgainStops() {
        Rig r = new Rig();
        r.idle(0.5);
        r.tap(() -> r.in.x = true, () -> r.in.x = false);
        r.idle(1.0);
        assertEquals(FlowerCollect.State.HOLD, r.logic.collect.state());
        r.in.ly = -1;
        ScoopFlowerLogic.Out o = r.step();
        assertEquals(FlowerCollect.COLLECTOR_POWER, o.rollers, 0);
        assertEquals(new TeleOpConfig().slowScale, o.drive[0], 1e-9);   // full stick = slow while the scoop is down
        assertTrue(r.logic.collect.active());                // sticks never cancel a manual collect
        r.in.ly = 0;
        r.tap(() -> r.in.x = true, () -> r.in.x = false);
        r.idle(1.0);
        assertFalse(r.logic.collect.active());
        assertEquals(1, r.deploys);
        assertEquals(1, r.stows);
    }

    @Test
    public void bCancelsAndANeedsAPose() {
        Rig r = new Rig();
        r.pose = false;
        r.idle(0.5);
        r.tap(() -> r.in.a = true, () -> r.in.a = false);
        assertFalse(r.logic.collect.active());
        assertTrue(r.logic.lastButton(), r.logic.lastButton().contains("no Pinpoint"));
        r.tap(() -> r.in.x = true, () -> r.in.x = false);    // X works without a pose
        r.idle(1.0);
        assertEquals(FlowerCollect.State.HOLD, r.logic.collect.state());
        r.tap(() -> r.in.b = true, () -> r.in.b = false);
        r.idle(1.0);
        assertFalse(r.logic.collect.active());
        assertEquals(1, r.stows);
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
}
