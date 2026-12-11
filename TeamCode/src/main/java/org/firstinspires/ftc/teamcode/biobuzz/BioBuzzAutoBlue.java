package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Disabled // 11 Dec OpMode cleanup: old v1 (BIOBUZZ) robot code, not LR1
@Autonomous(name = "OLD AUTO BLUE", group = "BioBuzz Old", preselectTeleOp = "BioBuzz TeleOp")
public class BioBuzzAutoBlue extends BioBuzzAutoBase {
    @Override
    protected HiveVision.Alliance alliance() {
        return HiveVision.Alliance.BLUE;
    }
}
