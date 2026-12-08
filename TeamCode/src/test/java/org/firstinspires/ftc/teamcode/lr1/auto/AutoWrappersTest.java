package org.firstinspires.ftc.teamcode.lr1.auto;

import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.junit.Test;

/** 8 Dec bug bash: which LR1 AUTO wrappers the Driver Station may show, and how they hand over to the TeleOp */
public class AutoWrappersTest {
    @Test
    public void theUnguardedScoringAutoIsHiddenForTheEvent() {
        assertTrue(LR1AutoRed.class.isAnnotationPresent(Disabled.class));
        assertTrue(LR1AutoBlue.class.isAnnotationPresent(Disabled.class));
    }
}
