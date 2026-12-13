package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** 13 Dec (team): as BioBuzz AUTO RED, but no camera, the GARDEN after every fire, park-by 27 s (see fixedPlan). */
@Autonomous(name = "BioBuzz AUTO RED FIXED", group = "BioBuzz", preselectTeleOp = "BioBuzz TeleOp PP")
public class BioBuzzPedroAutoRedFixed extends BioBuzzPedroAutoBase {
    @Override
    protected AutoField.Alliance alliance() {
        return AutoField.Alliance.RED;
    }

    @Override
    protected boolean fixedPlan() {
        return true;
    }
}
