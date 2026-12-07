package org.firstinspires.ftc.teamcode.lr1.teleop;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * 6 Dec: ONE driver, but the controller may be registered as gamepad 1 (START + A) OR gamepad 2 (START + B). Every LR
 * TeleOp reads the driver from BOTH, merged: a button is pressed when it is pressed on either; a stick / trigger takes
 * the one pushed further. (A second person must not hold the other gamepad.)
 */
public final class DriverPad {
    private DriverPad() {
    }

    /** the axis pushed further (sticks, triggers); NaN-safe */
    public static double axis(double a, double b) {
        if (!Double.isFinite(b)) {
            return a;
        }
        if (!Double.isFinite(a)) {
            return b;
        }
        return Math.abs(b) > Math.abs(a) ? b : a;
    }

    /** the gamepad buttons + sticks of both gamepads into {@code in} (the other fields are not touched) */
    public static void read(TeleOpLogic.Inputs in, Gamepad g1, Gamepad g2) {
        Gamepad a = g1 != null ? g1 : new Gamepad(), b = g2 != null ? g2 : new Gamepad();
        in.lx = axis(a.left_stick_x, b.left_stick_x);
        in.ly = axis(a.left_stick_y, b.left_stick_y);
        in.rx = axis(a.right_stick_x, b.right_stick_x);
        in.lt = Math.max(a.left_trigger, b.left_trigger);
        in.rt = Math.max(a.right_trigger, b.right_trigger);
        in.a = a.a || b.a;
        in.b = a.b || b.b;
        in.x = a.x || b.x;
        in.y = a.y || b.y;
        in.lb = a.left_bumper || b.left_bumper;
        in.rb = a.right_bumper || b.right_bumper;
        in.up = a.dpad_up || b.dpad_up;
        in.down = a.dpad_down || b.dpad_down;
        in.left = a.dpad_left || b.dpad_left;
        in.right = a.dpad_right || b.dpad_right;
        in.back = a.back || b.back;
        in.start = a.start || b.start;
        in.l3 = a.left_stick_button || b.left_stick_button;
        in.r3 = a.right_stick_button || b.right_stick_button;
    }

    /** which gamepad the driver is using right now (for the screen) */
    public static String which(Gamepad g1, Gamepad g2) {
        boolean one = active(g1), two = active(g2);
        return one && two ? "gamepad 1 + 2" : one ? "gamepad 1" : two ? "gamepad 2" : "-";
    }

    private static boolean active(Gamepad g) {
        return g != null && (!g.atRest() || g.a || g.b || g.x || g.y || g.left_bumper || g.right_bumper || g.dpad_up
                || g.dpad_down || g.dpad_left || g.dpad_right || g.back || g.start || g.left_stick_button
                || g.right_stick_button);
    }

    public static void rumble(Gamepad g1, Gamepad g2, int ms) {
        if (g1 != null) {
            g1.rumble(ms);
        }
        if (g2 != null) {
            g2.rumble(ms);
        }
    }
}
