package org.firstinspires.ftc.teamcode.lr1.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** LR1 competition TeleOp, BLUE alliance (HIVE / start mark / driver direction from FieldConstants) */
@TeleOp(name = "LR1 TeleOp BLUE", group = "LR1")
public class LR1TeleOpBlue extends LR1TeleOpBase {
    @Override
    protected FieldConstants.Alliance alliance() {
        return FieldConstants.Alliance.BLUE;
    }
}
