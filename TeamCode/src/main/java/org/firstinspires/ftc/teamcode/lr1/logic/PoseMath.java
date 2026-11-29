package org.firstinspires.ftc.teamcode.lr1.logic;

/** Small pose helpers for the Pinpoint checks (radians, CCW +). Pure Java. */
public final class PoseMath {
    private PoseMath() {
    }

    /**
     * Field displacement (x0, y0) -> (x1, y1) seen in the robot frame at the START heading h0:
     * {forward, left}.
     */
    public static double[] robotFrameDelta(double x0, double y0, double h0, double x1, double y1) {
        double dx = x1 - x0, dy = y1 - y0;
        double c = Math.cos(h0), s = Math.sin(h0);
        return new double[]{dx * c + dy * s, -dx * s + dy * c};
    }

    public static double wrapPi(double a) {
        double r = (a + Math.PI) % (2 * Math.PI);
        if (r < 0) {
            r += 2 * Math.PI;
        }
        return r - Math.PI;
    }

    /** turns a wrapped heading stream (-pi .. pi) into a continuous total rotation */
    public static class Unwrapper {
        private double last = Double.NaN, total = 0;

        public double update(double heading) {
            if (!Double.isNaN(last)) {
                total += wrapPi(heading - last);
            }
            last = heading;
            return total;
        }

        public double total() {
            return total;
        }

        public void reset() {
            last = Double.NaN;
            total = 0;
        }
    }
}
