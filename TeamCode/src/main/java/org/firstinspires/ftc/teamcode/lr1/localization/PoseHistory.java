package org.firstinspires.ftc.teamcode.lr1.localization;

/**
 * Short history of Pinpoint poses + turret angles, so a camera frame taken ~60 ms ago is matched with the pose and the
 * turret angle of THAT moment. Pure Java, fixed size, no allocation per sample.
 */
public final class PoseHistory {
    /** one interpolated sample: x, y (in), heading (rad), turret (deg) */
    public static final class Sample {
        public final double t, x, y, h, turretDeg;

        Sample(double t, double x, double y, double h, double turretDeg) {
            this.t = t;
            this.x = x;
            this.y = y;
            this.h = h;
            this.turretDeg = turretDeg;
        }
    }

    /** frames up to this far after the newest sample use the newest one */
    public static final double FUTURE_TOL_S = 0.05;

    private final double[] t, x, y, h, tur;
    private int head = 0, size = 0;

    public PoseHistory(int capacity) {
        t = new double[capacity];
        x = new double[capacity];
        y = new double[capacity];
        h = new double[capacity];
        tur = new double[capacity];
    }

    public void add(double time, double px, double py, double ph, double turretDeg) {
        if (size > 0 && time <= t[idx(size - 1)]) {
            return;
        }
        int i = (head + size) % t.length;
        if (size == t.length) {
            head = (head + 1) % t.length;
            i = (head + size - 1) % t.length;
        } else {
            size++;
        }
        t[i] = time;
        x[i] = px;
        y[i] = py;
        h[i] = ph;
        tur[i] = turretDeg;
    }

    public void clear() {
        size = 0;
        head = 0;
    }

    public int size() {
        return size;
    }

    /** every stored position moves by (dx, dy): a correction written to the Pinpoint */
    public void shift(double dx, double dy) {
        for (int k = 0; k < size; k++) {
            int i = idx(k);
            x[i] += dx;
            y[i] += dy;
        }
    }

    /** pose at time, linearly interpolated (heading along the short way); null if outside the history */
    public Sample at(double time) {
        if (size == 0 || Double.isNaN(time)) {
            return null;
        }
        int last = idx(size - 1);
        if (time >= t[last]) {
            return time - t[last] <= FUTURE_TOL_S ? new Sample(t[last], x[last], y[last], h[last], tur[last]) : null;
        }
        if (time < t[idx(0)]) {
            return null;
        }
        for (int k = size - 2; k >= 0; k--) {
            int a = idx(k), b = idx(k + 1);
            if (time >= t[a]) {
                double f = (time - t[a]) / (t[b] - t[a]);
                double dh = wrapPi(h[b] - h[a]);
                double ta = tur[a], tb = tur[b];
                double turret = Double.isNaN(ta) || Double.isNaN(tb) ? Double.NaN : ta + f * (tb - ta);
                return new Sample(time, x[a] + f * (x[b] - x[a]), y[a] + f * (y[b] - y[a]), wrapPi(h[a] + f * dh),
                        turret);
            }
        }
        return null;
    }

    private int idx(int k) {
        return (head + k) % t.length;
    }

    public static double wrapPi(double a) {
        double r = (a + Math.PI) % (2 * Math.PI);
        if (r < 0) {
            r += 2 * Math.PI;
        }
        return r - Math.PI;
    }
}
