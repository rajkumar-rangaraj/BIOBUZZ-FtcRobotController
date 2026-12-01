package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

/**
 * Scoop deploy / stow on a DOUBLE press (two presses within {@link TeleOpConfig#scoopDoublePressS}: a single bump
 * never swings the 170 deg scoop). Pure Java (unit tested).
 * <ul>
 *   <li>DEPLOY only with held == 0 (SOFTWARE_PLAN FLOWER inhibit: the scoop lifts the whole stack) and not while
 *       shooting; the servo drives onto the deploy-stop screw for SCOOP_MOVE_S, then its PWM goes OFF (it rests
 *       on the stop, never pushes into the floor);</li>
 *   <li>STOW any time: the servo keeps HOLDING STOW (PWM on), as after the component test;</li>
 *   <li>start: assumed stowed, not driven (nothing moves until the driver asks).</li>
 * </ul>
 */
public class ScoopControl {
    public enum State { STOWED_IDLE, DEPLOYING, DEPLOYED, STOWING, STOWED }

    public enum Cmd { NONE, DEPLOY, STOW, PWM_OFF }

    private final TeleOpConfig cfg;
    private State state = State.STOWED_IDLE;
    private double stateT = 0, lastPressT = -1e9;
    private String refused = "";

    public ScoopControl(TeleOpConfig cfg) {
        this.cfg = cfg;
    }

    /**
     * @param pressed  the scoop button was pressed this loop (edge)
     * @return what to do to the servo THIS loop (NONE = leave it)
     */
    public Cmd update(double t, boolean pressed, int held, boolean shooting) {
        Cmd out = Cmd.NONE;
        if (state == State.DEPLOYING && t - stateT >= LR1Config.SCOOP_MOVE_S) {
            state = State.DEPLOYED;
            stateT = t;
            out = Cmd.PWM_OFF;
        } else if (state == State.STOWING && t - stateT >= LR1Config.SCOOP_MOVE_S) {
            state = State.STOWED;
            stateT = t;
        }
        if (!pressed) {
            return out;
        }
        if (t - lastPressT > cfg.scoopDoublePressS) {
            lastPressT = t;                                  // first press: wait for the second
            return out;
        }
        lastPressT = -1e9;
        boolean down = state == State.DEPLOYING || state == State.DEPLOYED;
        if (down) {
            state = State.STOWING;
            stateT = t;
            refused = "";
            return Cmd.STOW;
        }
        if (held > 0) {
            refused = "SCOOP: " + held + " held - only with 0 (G407: it lifts the stack)";
            return out;
        }
        if (shooting) {
            refused = "SCOOP: not while shooting";
            return out;
        }
        refused = "";
        state = State.DEPLOYING;
        stateT = t;
        return Cmd.DEPLOY;
    }

    public State state() {
        return state;
    }

    /** last refused request (empty = none) */
    public String refused() {
        return refused;
    }
}
