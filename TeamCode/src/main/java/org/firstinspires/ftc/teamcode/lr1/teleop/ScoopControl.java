package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

/**
 * Scoop deploy / stow on a DOUBLE press (two presses within {@link TeleOpConfig#scoopDoublePressS}: a single bump
 * never swings the 170 deg scoop). Pure Java (unit tested). Review 1 Dec:
 * <ul>
 *   <li>any move only with the robot slow (sticks idle and, with a pose, < 2 in/s and < 10 deg/s), no roller grip
 *       in the last 0.6 s and not shooting; while it moves ({@link #moving()}) the TeleOp does not feed;</li>
 *   <li>start state UNKNOWN (it may be anywhere, PWM state unknown): the first command is always STOW (up, away from
 *       the floor; a position servo cannot be slowed without knowing where it is, so the swing is the normal one);
 *       deploy is refused until it has been stowed once;</li>
 *   <li>DEPLOY only with held == 0 (SOFTWARE_PLAN FLOWER inhibit: the scoop lifts the whole stack); the servo drives
 *       onto the deploy-stop screw, its PWM stays on for {@link LR1Config#SCOOP_PWM_OFF_S} (the MEASURED swing +
 *       0.15 s; feed stopped for SCOOP_MOVE_S), then goes OFF (it rests on the stop);</li>
 *   <li>STOW: the servo keeps HOLDING STOW (PWM on), as after the component test.</li>
 * </ul>
 */
public class ScoopControl {
    public enum State { UNKNOWN, DEPLOYING, DEPLOYED, STOWING, STOWED }

    public enum Cmd { NONE, DEPLOY, STOW, PWM_OFF }

    private final TeleOpConfig cfg;
    private State state = State.UNKNOWN;
    private double stateT = 0, lastPressT = -1e9;
    /** a refusal message is shown this long (s), then cleared (review 4 #5) */
    public static final double REFUSED_SHOW_S = 2.0;
    /** false = one press toggles (DriverMapLogic: A); true = two presses within scoopDoublePressS (TeleOpLogic) */
    public boolean doublePress = true;
    private String refused = "";
    private double refusedT = -1e9;
    /** DEPLOY: the PWM goes off this long after the command (NaN = nothing pending) */
    private double pwmOffAt = Double.NaN;

    public ScoopControl(TeleOpConfig cfg) {
        this.cfg = cfg;
    }

    /**
     * 6 Dec (driver map, MANUAL): the robot starts with the scoop STOWED (inside the start box), so the first press
     * DEPLOYS - a first press that only re-commands STOW looked like "A does nothing".
     */
    public void assumeStowed() {
        if (state == State.UNKNOWN) {
            state = State.STOWED;
        }
    }

    /**
     * @param pressed    the scoop button was pressed this loop (edge)
     * @param shooting   a volley runs / SHOOT is held
     * @param robotSlow  sticks idle and the robot (nearly) still
     * @param gripActive a roller grip was seen recently
     * @return what to do to the servo THIS loop (NONE = leave it)
     */
    public Cmd update(double t, boolean pressed, int held, boolean shooting, boolean robotSlow, boolean gripActive) {
        Cmd out = advance(t);
        if (!pressed) {
            return out;
        }
        if (doublePress && t - lastPressT > cfg.scoopDoublePressS) {
            lastPressT = t;                                  // first press: wait for the second
            return out;
        }
        lastPressT = -1e9;
        if (moving()) {
            refuse(t, "SCOOP: still moving");
            return out;
        }
        if (shooting) {
            refuse(t, "SCOOP: not while shooting");
            return out;
        }
        if (!robotSlow) {
            refuse(t, "SCOOP: stop the robot first (sticks idle)");
            return out;
        }
        if (gripActive) {
            refuse(t, "SCOOP: a ball is in the rollers' grip");
            return out;
        }
        boolean stow = state == State.UNKNOWN || state == State.DEPLOYED;
        if (stow) {
            state = State.STOWING;
            stateT = t;
            refused = "";
            pwmOffAt = Double.NaN;
            return Cmd.STOW;
        }
        if (held > 0) {
            refuse(t, "SCOOP: " + held + " held - only with 0 (G407: it lifts the stack)");
            return out;
        }
        refused = "";
        state = State.DEPLOYING;
        stateT = t;
        pwmOffAt = t + LR1Config.SCOOP_PWM_OFF_S;
        return Cmd.DEPLOY;
    }

    /**
     * The timed part only (DEPLOYING -> DEPLOYED, STOWING -> STOWED); {@link #update} calls it first. A caller that
     * must judge a press on the state of THIS loop calls it before (then update's own call is a no-op).
     *
     * @return PWM_OFF once, {@link LR1Config#SCOOP_PWM_OFF_S} after a DEPLOY command (the scoop rests on the deploy
     *         stop; never earlier - the PWM must stay on for the whole real swing), else NONE
     */
    public Cmd advance(double t) {
        if (!refused.isEmpty() && t - refusedT >= REFUSED_SHOW_S) {
            refused = "";
        }
        Cmd out = Cmd.NONE;
        if (state == State.DEPLOYING && t - stateT >= LR1Config.SCOOP_MOVE_S) {
            state = State.DEPLOYED;
            stateT = t;
        } else if (state == State.STOWING && t - stateT >= LR1Config.SCOOP_MOVE_S) {
            state = State.STOWED;
            stateT = t;
        }
        if (state == State.DEPLOYED && t >= pwmOffAt) {
            pwmOffAt = Double.NaN;
            out = Cmd.PWM_OFF;
        }
        return out;
    }
    private void refuse(double t, String why) {
        refused = why;
        refusedT = t;
    }

    /** the servo is swinging (no feed meanwhile) */
    public boolean moving() {
        return state == State.DEPLOYING || state == State.STOWING;
    }

    public State state() {
        return state;
    }

    /** last refused request, for {@link #REFUSED_SHOW_S} (empty = none) */
    public String refused() {
        return refused;
    }
}
