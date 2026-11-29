package org.firstinspires.ftc.teamcode.lr1.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/**
 * The Pedro AutoTune procedures wired to LR1 (same procedure classes as the BIOBUZZ robot, LR1 constants). They show
 * up at http://192.168.43.1:10158 on the robot Wi-Fi as "LR1 ...". Run them in this order (PEDRO_SETUP.md):
 * 1 Mecanum (motor directions), 2 Pinpoint (pod directions + offsets), 3 Foresight (velocities, braking, PIDFs),
 * 4 Tests (localization, line, curve, hold).
 */
public final class LR1PedroTuning {
    private LR1PedroTuning() {
    }

    /** enter fl / fr / bl / br when it asks for the names */
    @Tuner(name = "LR1 1 Mecanum Tuner")
    public static Procedure lr1MecanumTuner() {
        return new MecanumTuner();
    }

    /** enter "pinpoint" and the 4-bar pod type when it asks */
    @Tuner(name = "LR1 2 Pinpoint Tuner")
    public static Procedure lr1PinpointTuner() {
        return new PinpointTuner();
    }

    @Tuner(name = "LR1 3 Foresight Tuner")
    public static Procedure lr1ForesightTuner() {
        return new ForesightTuner(LR1PedroConstants::localizer, LR1PedroConstants::drivetrain);
    }

    @Tuner(name = "LR1 4 Tests")
    public static Procedure lr1Tests() {
        return new Tests(LR1PedroConstants::drivetrain, LR1PedroConstants::localizer,
                () -> new Foresight(LR1PedroConstants.foresightConfig));
    }
}
