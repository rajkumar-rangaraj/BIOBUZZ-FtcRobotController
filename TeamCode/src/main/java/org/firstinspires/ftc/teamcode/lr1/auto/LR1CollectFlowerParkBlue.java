package org.firstinspires.ftc.teamcode.lr1.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutoField;

@Autonomous(name = "LR1 AUTO COLLECT FLOWER + PARK BLUE", group = "LR1", preselectTeleOp = "LR1 TeleOp BLUE")
public class LR1CollectFlowerParkBlue extends LR1FlowerAutoBase {
    @Override
    protected AutoField.Alliance alliance() {
        return AutoField.Alliance.BLUE;
    }
}