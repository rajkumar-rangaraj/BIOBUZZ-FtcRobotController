package org.firstinspires.ftc.teamcode.lr1.hw;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** v17 blocker item 7 (per-spacer RETRACT, BLOCK 19 deg, servo conversion, clamp) and the flag-off default */
public class BlockerV17ConfigTest {
    @Test
    public void theFlagIsOffByDefaultAndTheV12PositionsAreTheDropGates() {
        assertFalse("v17 is not on the robot yet", LR1Config.BLOCKER_V17);
        assertEquals(70.0 / 300.0, LR1Config.BLOCKER_BLOCK_POS, 1e-12);
        assertEquals(0.0, LR1Config.BLOCKER_RETRACT_POS, 0);
        assertEquals("v12.1 drop gate: LOCK 70 deg (pos 0.233), UNLOCK 0 deg (pos 0.000)", LR1Config.blockerLine());
    }

    @Test
    public void oneRetractPerSpacerAndBlockAt19DegThroughThePlaceholderCalibration() {
        assertEquals(150, LR1Config.BlockerSpacer.S0.retractDeg, 0);
        assertEquals(156, LR1Config.BlockerSpacer.S15.retractDeg, 0);
        assertEquals(162, LR1Config.BlockerSpacer.S3.retractDeg, 0);
        assertEquals(LR1Config.BlockerSpacer.S0, LR1Config.BLOCKER_V17_SPACER);
        assertEquals(19.0, LR1Config.BLOCKER_V17_BLOCK_DEG, 0);
        assertEquals(LR1Config.BLOCKER_V17_POS_AT_0_DEG + 19.0 / LR1Config.SERVO_RANGE_DEG,
                LR1Config.BLOCKER_V17_BLOCK_POS, 1e-12);
        assertEquals(LR1Config.blockerV17Pos(150), LR1Config.BLOCKER_V17_RETRACT_POS, 1e-12);
        assertTrue(LR1Config.blockerV17Pos(162) > LR1Config.blockerV17Pos(156));
    }

    @Test
    public void everyV17CommandIsClampedToBlockUpToTheSpacersRetract() {
        double b = LR1Config.BLOCKER_V17_BLOCK_POS, r = LR1Config.BLOCKER_V17_RETRACT_POS;
        assertEquals(r, LR1Config.clampBlockerV17(r + 0.2), 0);
        assertEquals(b, LR1Config.clampBlockerV17(b - 0.2), 0);
        assertEquals((b + r) / 2, LR1Config.clampBlockerV17((b + r) / 2), 1e-12);
        assertEquals("NaN = BLOCK", b, LR1Config.clampBlockerV17(Double.NaN), 0);
        assertTrue(LR1Config.clampBlockerV17(LR1Config.blockerV17Pos(162)) <= r);
    }

    @Test
    public void theWrittenPositionIsTodaysWithTheFlagOff() {
        assertEquals(LR1Config.BLOCKER_BLOCK_POS, LR1Config.blockerPos(false), 0);
        assertEquals(LR1Config.BLOCKER_RETRACT_POS, LR1Config.blockerPos(true), 0);
    }

    @Test
    public void g8TheSpdtSwitchIsValidOnlyWithOppositeContacts() {
        assertEquals("pressed: NO low, NC high", Boolean.TRUE, LR1Config.decodeBlockerSwitch(false, true));
        assertEquals("released: NO high, NC low", Boolean.FALSE, LR1Config.decodeBlockerSwitch(true, false));
        assertEquals("unplugged: both pulled HIGH = invalid", null, LR1Config.decodeBlockerSwitch(true, true));
        assertEquals("zero-filled failed read: both LOW = invalid", null, LR1Config.decodeBlockerSwitch(false, false));
    }
}
