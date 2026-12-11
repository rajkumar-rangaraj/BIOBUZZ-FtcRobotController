package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Disabled // 11 Dec OpMode cleanup: old v1 (BIOBUZZ) robot code, not LR1
@Autonomous(name = "BioBuzz AUTO BLUE", group = "BioBuzz", preselectTeleOp = "BioBuzz TeleOp")
public class BioBuzzPedroAutoBlue extends BioBuzzPedroAutoBase {
    @Override
    protected AutoField.Alliance alliance() {
        return AutoField.Alliance.BLUE;
    }
}