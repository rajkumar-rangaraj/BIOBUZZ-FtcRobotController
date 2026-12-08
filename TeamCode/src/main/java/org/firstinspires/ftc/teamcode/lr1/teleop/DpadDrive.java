package org.firstinspires.ftc.teamcode.lr1.teleop;

/**
 * The D-pad part of the drive command in every LR TeleOp (RED, BLUE: field-centric; MANUAL: robot-centric). Pure Java
 * (unit tested). 8 Dec, coach: "if the D-pad is used, rotation is disabled" + "at high speed, when stopping, the robot
 * rotates":
 * <ul>
 *   <li>held: translation at {@link #DPAD_SPEED} (fastest wheel) in the held direction, the RIGHT STICK X still turns
 *       ({@link DriveMath#dpad}); the left stick is ignored;</li>
 *   <li>released: the translation ramps down to 0 over {@link #DPAD_STOP_S} (no instant stop that swings the robot);
 *       the right stick keeps turning; the left stick out of its deadband takes over at once (ramp ends);</li>
 *   <li>{@link #stop()} (B, a stop, a chord taking the D-pad): the D-pad part is 0 at once, and a D-pad still held
 *       drives again only after it was released.</li>
 * </ul>
 */
public class DpadDrive {
    /** D-pad translation: the fastest wheel at this power (before the turn is added) */
    public static final double DPAD_SPEED = 0.85;
    /** D-pad released: its translation ramps from full to 0 over this (s) */
    public static final double DPAD_STOP_S = 0.3;

    private double dirF = 0, dirL = 0, releaseT = Double.NaN, ramp = 0;
    private boolean held = false, blocked = false;

    /**
     * @param up,down,left,right the D-pad as usable for driving this loop (masked by START / BACK chords)
     * @param physical           ANY D-pad button physically down (unmasked): a {@link #stop()} lasts until this is
     *                           false - a mask (START held) never counts as a release
     * @param leftStickActive    the left stick is out of its deadband (takes over a release ramp)
     * @return the D-pad translation scale now: 1 while held, falling to 0 over {@link #DPAD_STOP_S} after a release;
     * 0 = no D-pad part (the sticks drive)
     */
    public double update(double t, boolean up, boolean down, boolean left, boolean right, boolean physical,
                         boolean leftStickActive) {
        boolean any = up || down || left || right;
        if (!physical && !any) {
            blocked = false;                                // a PHYSICAL release ends a stop
        }
        if (any && !blocked) {
            held = true;
            dirF = (up ? 1 : 0) - (down ? 1 : 0);
            dirL = (left ? 1 : 0) - (right ? 1 : 0);
            releaseT = Double.NaN;
            ramp = 1;
        } else {
            if (held) {
                held = false;
                releaseT = t;                               // the ramp starts at full on the release loop
            }
            if (Double.isNaN(releaseT) || leftStickActive) {
                releaseT = Double.NaN;
                ramp = 0;
            } else {
                ramp = Math.max(0, 1 - (t - releaseT) / DPAD_STOP_S);
                if (ramp == 0) {
                    releaseT = Double.NaN;
                }
            }
        }
        return ramp;
    }

    /** the D-pad drives this loop (held, or its release ramp is running) */
    public boolean engaged() {
        return ramp > 0 || held;
    }

    /** the D-pad is held for driving (not ramping) */
    public boolean held() {
        return held;
    }

    /** the release ramp runs */
    public boolean ramping() {
        return !held && ramp > 0;
    }

    /**
     * B / any stop: the D-pad part is 0 at once; a D-pad held now (or pressed in this same loop) drives again only
     * after a physical release. Call BEFORE {@link #update} in the loop: the stop wins over a new direction.
     */
    public void stop() {
        blocked = true;
        held = false;
        ramp = 0;
        releaseT = Double.NaN;
    }

    /**
     * Wheel powers {FL, FR, BL, BR} for this loop (call after {@link #update}; only while {@link #engaged()}):
     * the held direction x the ramp, plus the right stick X turn.
     */
    public double[] powers(double rx, boolean fieldCentric, double headingRad, double driverForwardRad,
                           TeleOpConfig cfg) {
        return DriveMath.dpad(dirF, dirL, DriveMath.turn(rx, cfg), ramp, fieldCentric, headingRad, driverForwardRad);
    }
}
