package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.localization.FusedLocalizer;
import org.firstinspires.ftc.teamcode.lr1.localization.LR1Localizer;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Turret;

/**
 * The ONE place the TeleOp gets its localizer: the fused Pinpoint + turret-camera AprilTag localizer (lr1.localization,
 * merged from branch lr1-loc), wrapped in a {@link FallbackLocalizer}: if the fused one cannot be built (INIT) or throws
 * at run time, it is closed and {@link PinpointOnlyLocalizer} takes over for the rest of the OpMode.
 */
public final class LocalizerProvider {
    /** false = Pinpoint only (e.g. camera problems at an event) */
    public static boolean USE_CAMERA = true;

    private LocalizerProvider() {
    }

    public static LR1Localizer create(LR1Hardware hw, Turret turret, FieldConstants.Alliance alliance) {
        return new FallbackLocalizer(() -> new FusedLocalizer(hw, turret, alliance == FieldConstants.Alliance.RED
                ? AutoField.Alliance.RED : AutoField.Alliance.BLUE, USE_CAMERA, false),
                () -> new PinpointOnlyLocalizer(hw.pinpoint, FieldConstants.start(alliance)));
    }
}
