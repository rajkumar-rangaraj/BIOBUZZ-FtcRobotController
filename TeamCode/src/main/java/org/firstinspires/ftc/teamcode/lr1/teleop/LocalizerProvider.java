package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.localization.LR1Localizer;

/**
 * The ONE place the TeleOp gets its localizer. Today: {@link PinpointOnlyLocalizer} (Pinpoint alone). INTEGRATION:
 * swap the body for the fused Pinpoint + AprilTag localizer from branch lr1-loc (package lr1.localization), built
 * from the same hardware and start pose - nothing else in the TeleOp changes.
 */
public final class LocalizerProvider {
    private LocalizerProvider() {
    }

    public static LR1Localizer create(LR1Hardware hw, FieldConstants.Alliance alliance) {
        return new PinpointOnlyLocalizer(hw.pinpoint, FieldConstants.start(alliance));
    }
}
