package org.firstinspires.ftc.teamcode.lr1.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** LR1 competition TeleOp, RED alliance (HIVE / start mark / driver direction from FieldConstants) */
@TeleOp(name = "LR1 TeleOp RED", group = "LR1")
public class LR1TeleOpRed extends LR1TeleOpBase {
    @Override
    protected FieldConstants.Alliance alliance() {
        return FieldConstants.Alliance.RED;
    }
}
