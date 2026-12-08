package org.firstinspires.ftc.teamcode.lr1.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutoField;

@Autonomous(name = "LR1 LEAVE BALLS + PARK BLUE", group = "LR1", preselectTeleOp = "LR1 TeleOp BLUE")
public class LR1LeaveBallsParkBlue extends LR1ParkAutoBase {
    @Override
    protected AutoField.Alliance alliance() {
        return AutoField.Alliance.BLUE;
    }

    @Override
    protected ParkPlan.Mode mode() {
        return ParkPlan.Mode.LEAVE_BALLS;
    }
}