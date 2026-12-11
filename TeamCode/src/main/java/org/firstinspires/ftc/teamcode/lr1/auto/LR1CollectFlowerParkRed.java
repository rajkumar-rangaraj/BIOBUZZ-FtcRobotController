package org.firstinspires.ftc.teamcode.lr1.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutoField;

@Autonomous(name = "LR1 AUTO COLLECT FLOWER + PARK RED", group = "LR1", preselectTeleOp = "LR1 TeleOp RED")
public class LR1CollectFlowerParkRed extends LR1FlowerAutoBase {
    @Override
    protected AutoField.Alliance alliance() {
        return AutoField.Alliance.RED;
    }
}