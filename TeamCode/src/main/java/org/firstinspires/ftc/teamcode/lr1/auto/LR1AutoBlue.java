package org.firstinspires.ftc.teamcode.lr1.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.auto.AutoField;

/** 8 Dec bug bash (BB07 #1/#2/#4/#7): the scoring route is not guarded (HIVE / partner slot B overlap, no in-flight
 * watchdog, ~1 in wall gap) - HIDDEN for the 13 Dec event; use LR1 PARK / LEAVE BALLS + PARK. */
@Disabled
@Autonomous(name = "LR1 AUTO BLUE (skeleton)", group = "LR1", preselectTeleOp = "LR1 TeleOp BLUE")
public class LR1AutoBlue extends LR1AutoBase {
    @Override
    protected AutoField.Alliance alliance() {
        return AutoField.Alliance.BLUE;
    }
}
