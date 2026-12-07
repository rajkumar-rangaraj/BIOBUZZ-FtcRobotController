package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

public class ScoopControlTest {
    private final ScoopControl s = new ScoopControl(new TeleOpConfig());

    private ScoopControl.Cmd dbl(double t, int held, boolean shooting, boolean slow, boolean grip) {
        s.update(t, true, held, shooting, slow, grip);
        return s.update(t + 0.1, true, held, shooting, slow, grip);
    }

    @Test
    public void singlePressNeverMovesIt() {
        assertEquals(ScoopControl.Cmd.NONE, s.update(1.0, true, 0, false, true, false));
        assertEquals(ScoopControl.Cmd.NONE, s.update(2.0, true, 0, false, true, false));    // too late for a double
        assertEquals(ScoopControl.State.UNKNOWN, s.state());
    }

    @Test
    public void unknownStartGoesToStowFirstThenDeploysThenPwmOff() {
        assertEquals("the first command from UNKNOWN is STOW", ScoopControl.Cmd.STOW, dbl(1.0, 0, false, true, false));
        assertTrue(s.moving());
        s.update(1.1 + LR1Config.SCOOP_MOVE_S + 0.01, false, 0, false, true, false);
        assertEquals(ScoopControl.State.STOWED, s.state());
        assertEquals(ScoopControl.Cmd.DEPLOY, dbl(3.0, 0, false, true, false));
        assertEquals(ScoopControl.Cmd.NONE, s.update(3.1 + LR1Config.SCOOP_MOVE_S / 2, false, 0, false, true, false));
        // swing over (feed may run again) but the PWM stays ON until SCOOP_PWM_OFF_S: never off mid-swing
        assertEquals(ScoopControl.Cmd.NONE, s.update(3.1 + LR1Config.SCOOP_MOVE_S + 0.01, false, 0, false, true,
                false));
        assertEquals(ScoopControl.State.DEPLOYED, s.state());
        assertFalse(s.moving());
        assertEquals(ScoopControl.Cmd.NONE, s.update(3.1 + LR1Config.SCOOP_PWM_OFF_S - 0.01, false, 0, false, true,
                false));
        assertEquals(ScoopControl.Cmd.PWM_OFF, s.update(3.1 + LR1Config.SCOOP_PWM_OFF_S + 0.01, false, 0, false, true,
                false));
        assertEquals("only once", ScoopControl.Cmd.NONE, s.update(3.5 + LR1Config.SCOOP_PWM_OFF_S, false, 0, false,
                true, false));
        assertEquals(ScoopControl.Cmd.STOW, dbl(5.0, 2, false, true, false));
    }

    @Test
    public void refusedWhileMovingFastGrippingShootingOrHoldingBalls() {
        dbl(1.0, 0, false, true, false);
        s.update(2.0, false, 0, false, true, false);
        assertEquals(ScoopControl.State.STOWED, s.state());
        assertEquals(ScoopControl.Cmd.NONE, dbl(3.0, 0, false, false, false));
        assertTrue(s.refused().contains("stop the robot"));
        assertEquals(ScoopControl.Cmd.NONE, dbl(4.0, 0, false, true, true));
        assertTrue(s.refused().contains("grip"));
        assertEquals(ScoopControl.Cmd.NONE, dbl(5.0, 0, true, true, false));
        assertTrue(s.refused().contains("shooting"));
        assertEquals(ScoopControl.Cmd.NONE, dbl(6.0, 1, false, true, false));
        assertTrue(s.refused().contains("held"));
        assertEquals(ScoopControl.State.STOWED, s.state());
    }

    @Test
    public void aRefusalIsClearedTwoSecondsLater() {
        assertEquals(ScoopControl.Cmd.NONE, dbl(1.0, 0, false, false, false));   // refused at 1.1
        assertTrue(s.refused().contains("stop the robot"));
        s.update(3.0, false, 0, false, true, false);
        assertFalse(s.refused().isEmpty());
        s.update(3.11, false, 0, false, true, false);
        assertTrue(s.refused().isEmpty());
    }

    @Test
    public void assumedStowedFirstPressDeploysAndAStowCancelsThePendingPwmOff() {
        ScoopControl d = new ScoopControl(new TeleOpConfig());
        d.doublePress = false;
        d.assumeStowed();
        assertEquals(ScoopControl.Cmd.DEPLOY, d.update(1.0, true, 0, false, true, false));
        d.update(1.0 + LR1Config.SCOOP_MOVE_S + 0.01, false, 0, false, true, false);
        assertEquals(ScoopControl.Cmd.STOW, d.update(1.7, true, 0, false, true, false));
        assertEquals("STOW keeps holding: no PWM off", ScoopControl.Cmd.NONE,
                d.update(1.0 + LR1Config.SCOOP_PWM_OFF_S + 0.5, false, 0, false, true, false));
    }
}