package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

public class ScoopControlTest {
    private final ScoopControl s = new ScoopControl(new TeleOpConfig());

    @Test
    public void singlePressNeverMovesIt() {
        assertEquals(ScoopControl.Cmd.NONE, s.update(1.0, true, 0, false));
        assertEquals(ScoopControl.Cmd.NONE, s.update(2.0, true, 0, false));    // too late for a double press
        assertEquals(ScoopControl.State.STOWED_IDLE, s.state());
    }

    @Test
    public void doublePressDeploysThenPwmOffThenStowsAndHolds() {
        s.update(1.0, true, 0, false);
        assertEquals(ScoopControl.Cmd.DEPLOY, s.update(1.2, true, 0, false));
        assertEquals(ScoopControl.Cmd.NONE, s.update(1.2 + LR1Config.SCOOP_MOVE_S / 2, false, 0, false));
        assertEquals(ScoopControl.Cmd.PWM_OFF, s.update(1.2 + LR1Config.SCOOP_MOVE_S + 0.01, false, 0, false));
        assertEquals(ScoopControl.State.DEPLOYED, s.state());
        s.update(3.0, true, 2, true);
        assertEquals("stow is always allowed", ScoopControl.Cmd.STOW, s.update(3.1, true, 2, true));
        s.update(3.1 + LR1Config.SCOOP_MOVE_S + 0.01, false, 2, false);
        assertEquals(ScoopControl.State.STOWED, s.state());
    }

    @Test
    public void deployNeedsZeroHeldAndNoShooting() {
        s.update(1.0, true, 1, false);
        assertEquals(ScoopControl.Cmd.NONE, s.update(1.1, true, 1, false));
        assertTrue(s.refused().contains("held"));
        s.update(2.0, true, 0, true);
        assertEquals(ScoopControl.Cmd.NONE, s.update(2.1, true, 0, true));
        assertTrue(s.refused().contains("shooting"));
        assertEquals(ScoopControl.State.STOWED_IDLE, s.state());
    }
}
