package org.firstinspires.ftc.teamcode.biobuzz;

/**
 * What the TeleOps need from the windmill feed: the pocket-by-pocket {@link ShotFeeder} or the continuous
 * {@link ContinuousFire} (BioBuzzConstants.CONTINUOUS_FIRE).
 */
public interface WindmillFeeder {

    /**
     * @param flywheelReady flywheel at speed
     * @param gateOk        the aim gate (and anything else) lets a ball go
     * @param wantFire      FIRE held / a volley runs
     * @return windmill power to apply this loop
     */
    double update(double t, int indexerTicks, boolean flywheelReady, boolean gateOk, boolean wantFire);

    /** Stop and go idle (the driver's manual unjam). */
    void reset();

    /** Event text from the last update, null if none. "SHOT n" = a pocket finished / passed, "JAM n" = a jam. */
    String event();

    /** The windmill is being turned for a shot. */
    boolean feeding();

    /** The next pocket boundary (encoder ticks). */
    double targetTicks();

    /** Pockets finished / passed so far (only ever grows). */
    int shots();

    int jams();

    /** Gave up on a jam: waits for FIRE to be released. */
    boolean jammed();

    String stateName();
}
