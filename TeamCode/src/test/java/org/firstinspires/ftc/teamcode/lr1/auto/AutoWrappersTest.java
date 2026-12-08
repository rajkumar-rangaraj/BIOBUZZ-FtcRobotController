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

    @Test
    public void everyAutoPreselectsTheTeleOpOfItsAlliance() {
        Class<?>[] red = {LR1AutoRed.class, LR1ParkRed.class, LR1LeaveBallsParkRed.class};
        Class<?>[] blue = {LR1AutoBlue.class, LR1ParkBlue.class, LR1LeaveBallsParkBlue.class};
        for (Class<?> c : red) {
            org.junit.Assert.assertEquals(c.getSimpleName(), "LR1 TeleOp RED",
                    c.getAnnotation(com.qualcomm.robotcore.eventloop.opmode.Autonomous.class).preselectTeleOp());
        }
        for (Class<?> c : blue) {
            org.junit.Assert.assertEquals(c.getSimpleName(), "LR1 TeleOp BLUE",
                    c.getAnnotation(com.qualcomm.robotcore.eventloop.opmode.Autonomous.class).preselectTeleOp());
        }
        org.junit.Assert.assertEquals("LR1 TeleOp RED", org.firstinspires.ftc.teamcode.lr1.teleop.LR1TeleOpRed.class
                .getAnnotation(com.qualcomm.robotcore.eventloop.opmode.TeleOp.class).name());
        org.junit.Assert.assertEquals("LR1 TeleOp BLUE", org.firstinspires.ftc.teamcode.lr1.teleop.LR1TeleOpBlue.class
                .getAnnotation(com.qualcomm.robotcore.eventloop.opmode.TeleOp.class).name());
    }
}
