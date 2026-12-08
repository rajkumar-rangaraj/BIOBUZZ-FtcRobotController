package org.firstinspires.ftc.teamcode.lr1.teleop;

import java.util.List;

/**
 * What {@link LR1TeleOpBase} needs from a driver map: {@link TeleOpLogic} (the old map) or {@link DriverMapLogic}
 * (the 5 Dec driver map). Both take the same Inputs and give the same Outputs.
 */
public interface TeleOpBrain {
    TeleOpLogic.Outputs update(TeleOpLogic.Inputs in);

    /** telemetry lines (the OpMode prints them every few loops) */
    List<String> describe(TeleOpLogic.Inputs in);

    /** the OpMode's Turret refused the turret-fault clear this loop asked for */
    void turretClearFailed();

    ShotSolver solver();

    double turretTargetDeg();

    boolean aimed();

    /** the logic-specific CSV columns: shoot, held, intake, shots, dip, dipBaseValid, gate */
    Object[] logTail();

    /** something is feeding: log every loop */
    boolean busy();

    /** the OpMode wrote BLOCK at {@code t} (the PLAY write: a blocker AUTO left open may still be closing) */
    default void blockerClosedAt(double t) {
    }
}
