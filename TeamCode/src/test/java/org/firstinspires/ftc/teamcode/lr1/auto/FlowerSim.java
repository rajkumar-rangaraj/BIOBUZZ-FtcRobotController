package org.firstinspires.ftc.teamcode.lr1.auto;

import org.firstinspires.ftc.teamcode.auto.AutoField;

/**
 * Kinematic test robot for the FLOWER collect / AUTO sims: wheel powers {FL, FR, BL, BR} (MecanumMix order, hub speed
 * control: power = fraction of the top speed) -> robot-frame motion; Pedro legs = straight line at a set speed with a
 * linear heading. An optional stop face (the FLOWER) blocks forward travel past a point.
 */
public final class FlowerSim {
    public static final double V_FWD = 77.17, V_LEFT = 59.96, W_RAD = 5.0;
    /** Pedro's deceleration into a leg end (in/s^2) - FlowerPlan.PEDRO_DECEL_MODEL_IN_S2 */
    public static double DECEL = 60.0;
    public double lastSpeed = 0;

    public double x, y, hDeg;
    /** stop face: travel along {@code blockDirDeg} from {@code blockFrom} is limited to {@code blockMax} (NaN = none) */
    public AutoField.Pose blockFrom;
    public double blockDirDeg, blockMax = Double.NaN;
    /** Pedro leg in progress */
    private AutoField.Pose legFrom, legTo;
    private double legS, legLen, legSpeed;

    public FlowerSim(AutoField.Pose p) {
        x = p.x;
        y = p.y;
        hDeg = p.headingDeg;
    }

    public AutoField.Pose pose() {
        return new AutoField.Pose(x, y, hDeg);
    }

    public void drive(double[] p, double dt) {
        if (p == null) {
            return;
        }
        double f = (p[0] + p[1] + p[2] + p[3]) / 4, l = (-p[0] + p[1] + p[2] - p[3]) / 4;
        double w = (-p[0] + p[1] - p[2] + p[3]) / 4;
        double h = Math.toRadians(hDeg), c = Math.cos(h), s = Math.sin(h);
        double vf = f * V_FWD, vl = l * V_LEFT;
        x += (vf * c - vl * s) * dt;
        y += (vf * s + vl * c) * dt;
        hDeg = AutoField.normalizeDeg(hDeg + Math.toDegrees(w * W_RAD * dt));
        clamp();
    }

    private void clamp() {
        if (blockFrom == null || Double.isNaN(blockMax)) {
            return;
        }
        double d = Math.toRadians(blockDirDeg), ux = Math.cos(d), uy = Math.sin(d);
        double along = (x - blockFrom.x) * ux + (y - blockFrom.y) * uy;
        if (along > blockMax) {
            x -= (along - blockMax) * ux;
            y -= (along - blockMax) * uy;
        }
    }

    /** start a Pedro leg (speed in in/s) */
    public void follow(AutoField.Pose to, double speedInS) {
        legFrom = pose();
        legTo = to;
        legS = 0;
        legLen = Math.max(1e-6, legFrom.distanceTo(to));
        legSpeed = speedInS;
    }

    public void stopLeg() {
        legTo = null;
    }

    public boolean busy() {
        return legTo != null;
    }

    public void stepLeg(double dt) {
        if (legTo == null) {
            return;
        }
        // 11 Dec: Pedro slows down into the leg end (uniform deceleration DECEL, at least 3 in/s to finish)
        double v = Math.min(legSpeed, Math.max(3.0, Math.sqrt(2 * DECEL * (legLen - legS))));
        lastSpeed = v;
        legS = Math.min(legLen, legS + v * dt);
        double u = legS / legLen;
        x = legFrom.x + (legTo.x - legFrom.x) * u;
        y = legFrom.y + (legTo.y - legFrom.y) * u;
        double h1 = FlowerPlan.endHeadingDeg(legFrom.headingDeg, legTo.headingDeg);
        hDeg = AutoField.normalizeDeg(legFrom.headingDeg + (h1 - legFrom.headingDeg) * u);
        if (legS >= legLen) {
            legTo = null;
        }
    }
}
