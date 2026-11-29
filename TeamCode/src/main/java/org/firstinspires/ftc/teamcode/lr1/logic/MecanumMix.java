package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * Mecanum wheel mix, Pedro / Pinpoint axes: forward = +x, strafe + = LEFT (+y), turn + = CCW. Order of the arrays:
 * {FL, FR, BL, BR}. Powers are scaled down together so none is above 1. Pure Java.
 */
public final class MecanumMix {
    private MecanumMix() {
    }

    public static final int FL = 0, FR = 1, BL = 2, BR = 3;
    public static final String[] WHEELS = {"fl", "fr", "bl", "br"};

    public static double[] mix(double forward, double left, double ccw) {
        double[] p = {
                forward - left - ccw,   // FL
                forward + left + ccw,   // FR
                forward + left - ccw,   // BL
                forward - left + ccw    // BR
        };
        double max = 1.0;
        for (double v : p) {
            max = Math.max(max, Math.abs(v));
        }
        for (int i = 0; i < p.length; i++) {
            p[i] /= max;
        }
        return p;
    }

    /** robot motions the drive test runs, with the wheel directions each one must give */
    public enum Motion {
        FORWARD(1, 0, 0), BACKWARD(-1, 0, 0), LEFT(0, 1, 0), RIGHT(0, -1, 0), TURN_CCW(0, 0, 1), TURN_CW(0, 0, -1);

        public final double forward, left, ccw;

        Motion(double forward, double left, double ccw) {
            this.forward = forward;
            this.left = left;
            this.ccw = ccw;
        }

        public double[] powers(double scale) {
            return mix(forward * scale, left * scale, ccw * scale);
        }

        /** expected encoder sign per wheel (+1 / -1) when every wheel encoder counts UP for "wheel rolls forward" */
        public int[] signs() {
            double[] p = mix(forward, left, ccw);
            int[] s = new int[p.length];
            for (int i = 0; i < p.length; i++) {
                s[i] = (int) Math.signum(p[i]);
            }
            return s;
        }
    }
}
