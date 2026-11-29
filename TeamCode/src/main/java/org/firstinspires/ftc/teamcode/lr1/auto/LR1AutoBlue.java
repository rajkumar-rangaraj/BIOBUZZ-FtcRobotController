package org.firstinspires.ftc.teamcode.lr1.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutoField;

@Autonomous(name = "LR1 AUTO BLUE (skeleton)", group = "LR1")
public class LR1AutoBlue extends LR1AutoBase {
    @Override
    protected AutoField.Alliance alliance() {
        return AutoField.Alliance.BLUE;
    }
}
