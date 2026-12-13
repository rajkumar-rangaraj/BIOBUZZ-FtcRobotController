package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** 13 Dec (team): as BioBuzz AUTO BLUE, but no camera, the GARDEN after every fire, park-by 27 s (see fixedPlan). */
@Autonomous(name = "BioBuzz AUTO BLUE FIXED", group = "BioBuzz", preselectTeleOp = "BioBuzz TeleOp PP")
public class BioBuzzPedroAutoBlueFixed extends BioBuzzPedroAutoBase {
    @Override
    protected AutoField.Alliance alliance() {
        return AutoField.Alliance.BLUE;
    }

    @Override
    protected boolean fixedPlan() {
        return true;
    }
}
