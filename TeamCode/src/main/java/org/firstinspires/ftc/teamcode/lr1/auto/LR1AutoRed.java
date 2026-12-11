package org.firstinspires.ftc.teamcode.lr1.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutoField;

@Autonomous(name = "LR1 AUTO RED (skeleton)", group = "LR1")
public class LR1AutoRed extends LR1AutoBase {
    @Override
    protected AutoField.Alliance alliance() {
        return AutoField.Alliance.RED;
    }
}
