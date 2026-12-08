package org.firstinspires.ftc.teamcode.lr1.localization;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

/** 8 Dec bug bash (BB01 F2, BB05 #6, BB10 #4): who may set / keep / overwrite the carried pose */
public class PoseSessionTest {
    @After
    public void clean() {
        PoseSession.invalidate("test end");
    }

    @Test
    public void aHealthyAutoCarryRefusesTheInitStartMarkHold() {
        PoseSession.markValidFromAuto("AUTO ended healthy");
        assertTrue(PoseSession.valid() && PoseSession.fromAuto());
        String no = PoseSession.initStartMarkRefusal(true);
        assertNotNull(no);
        assertTrue(no, no.startsWith("A refused"));
        assertNull("an UNHEALTHY carried pose may be re-set on the mark", PoseSession.initStartMarkRefusal(false));
        PoseSession.markValid("start mark confirmed in TeleOp INIT");
        assertFalse(PoseSession.fromAuto());
        assertNull("a TeleOp-set pose may be re-set", PoseSession.initStartMarkRefusal(true));
        PoseSession.invalidate("LR1 PARK AUTO INIT");
        assertNull("no pose: A allowed", PoseSession.initStartMarkRefusal(true));
        assertFalse(PoseSession.valid());
    }

    @Test
    public void aTeleOpStartConsumesTheAutoCarryButKeepsThePose() {
        PoseSession.markValidFromAuto("AUTO ended healthy");
        PoseSession.consumeAutoCarry();                      // LR1TeleOpBase right after PLAY
        assertTrue(PoseSession.valid());
        assertFalse(PoseSession.fromAuto());
        assertNull("a later TeleOp may re-set it on the mark", PoseSession.initStartMarkRefusal(true));
    }
}
