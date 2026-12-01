package org.firstinspires.ftc.teamcode.lr1.localization;

import static org.firstinspires.ftc.teamcode.lr1.localization.LocalizationConfig.*;

import java.util.Locale;

/**
 * The fusion logic of {@link FusedLocalizer} without any hardware. Pure Java (unit-tested).
 *
 * <ul>
 *   <li>The Pinpoint is the pose (x, y, heading, field velocity); every sample goes into a {@link PoseHistory}.</li>
 *   <li>Health: Pinpoint READY, finite numbers, and no raw jump faster than the robot can move (latched until a reset
 *       or a camera SNAP).</li>
 *   <li>A CELL sighting becomes a robot position with the pose + turret angle at the FRAME time
 *       ({@link CameraGeometry}); heading is never taken from the camera. Gates, in order: Pinpoint healthy, finite
 *       input, frame age, write hold-off, tag count / decision margin, robot / turret / camera-yaw speed, history,
 *       floor range, CELL height (UP CELL), which of the HIVE's two places fits (with a margin).</li>
 *   <li>Residual &lt;= REJECT_IN: BLENDED (gain 0.35 with 2+ tags, 0.15 with one, step capped). Further: OUTLIER;
 *       SNAP_AFTER outliers in a row that agree within AGREE_IN and land on a plausible spot: SNAPPED (full step).</li>
 *   <li>An accepted correction moves the pose and the history at once; the caller writes it to the Pinpoint.</li>
 * </ul>
 */
public final class FusionCore {

    public enum Verdict { BLENDED, SNAPPED, OUTLIER, REJECTED }

    public static final class Decision {
        public final Verdict verdict;
        public final String reason;
        /** robot position the sighting gives (NaN when rejected early) */
        public final double measX, measY;
        public final double residualIn, heightIn, rangeIn;
        /** correction applied to the pose (0 unless BLENDED / SNAPPED) */
        public final double dx, dy;

        Decision(Verdict v, String reason, double measX, double measY, double residualIn, double heightIn,
                 double rangeIn, double dx, double dy) {
            this.verdict = v;
            this.reason = reason;
            this.measX = measX;
            this.measY = measY;
            this.residualIn = residualIn;
            this.heightIn = heightIn;
            this.rangeIn = rangeIn;
            this.dx = dx;
            this.dy = dy;
        }

        public boolean accepted() {
            return verdict == Verdict.BLENDED || verdict == Verdict.SNAPPED;
        }

        /** the correction must be written to the Pinpoint */
        public boolean moves() {
            return accepted() && (dx != 0 || dy != 0);
        }

        @Override
        public String toString() {
            return Double.isNaN(residualIn) ? verdict + " " + reason
                    : String.format(Locale.US, "%s %s (%.1f in)", verdict, reason, residualIn);
        }
    }

    private final CameraGeometry.Mount mount;
    private final PoseHistory history = new PoseHistory(64);

    private double x = Double.NaN, y = Double.NaN, h = Double.NaN, vx = 0, vy = 0, omega = 0;
    private double turretDeg = Double.NaN, turretVel = Double.NaN;
    /** translation and heading jumps are SEPARATE faults: a camera XY snap can only ever clear the translation one */
    private boolean ready = false, finite = false, velFinite = false, inField = false, transJump = false,
            headJump = false, havePose = false;
    private String healthReason = "no Pinpoint sample yet";
    private double lastT = Double.NaN, lastRawX, lastRawY, lastRawH;
    private int grace = 0;
    private double lastWriteT = -1e9;

    private int outliers = 0;
    private double lastOutRx = Double.NaN, lastOutRy = Double.NaN, lastOutFrameT = Double.NaN;
    private boolean duplicate = false;

    private int blended = 0, snapped = 0, rejected = 0, outlierCount = 0;
    private double lastFixT = Double.NaN;
    private Decision last = null;

    public FusionCore(CameraGeometry.Mount mount) {
        this.mount = mount;
    }

    public static FusionCore standard() {
        return new FusionCore(CameraGeometry.standard());
    }

    /** the pose was set exactly (start, resetTo): history, outliers and the jump latch start again */
    public void reset(double t, double px, double py, double ph) {
        history.clear();
        x = px;
        y = py;
        h = ph;
        transJump = false;
        headJump = false;
        outliers = 0;
        lastOutRx = lastOutRy = lastOutFrameT = Double.NaN;
        grace = WRITE_GRACE_SAMPLES;
        lastWriteT = t;
        lastT = Double.NaN;
    }

    /**
     * One Pinpoint sample (Pedro field frame).
     *
     * @param omegaRadS heading rate (rad/s)
     * @param turretDeg turret angle now (NaN = not zeroed / no turret)
     */
    public void onPinpoint(double t, double px, double py, double ph, double pvx, double pvy, double omegaRadS,
                           boolean pinpointReady, double turretDeg, double turretVelDegS) {
        this.ready = pinpointReady;
        this.turretDeg = turretDeg;
        this.turretVel = turretVelDegS;
        finite = isFinite(px) && isFinite(py) && isFinite(ph);
        if (!finite) {
            healthReason = "Pinpoint gave NaN";
            return;
        }
        if (!pinpointReady) {
            healthReason = "Pinpoint not READY";
        }
        if (isFinite(lastT) && t > lastT && grace == 0) {
            double dt = t - lastT;
            double move = Math.hypot(px - lastRawX, py - lastRawY);
            double turn = Math.abs(PoseHistory.wrapPi(ph - lastRawH));
            if (move > POSE_MAX_SPEED_IN_S * dt + POSE_JUMP_MARGIN_IN) {
                transJump = true;
                healthReason = String.format(Locale.US, "Pinpoint JUMP %.1f in in %.0f ms", move, dt * 1000);
            }
            if (turn > POSE_MAX_TURN_RAD_S * dt + 0.2) {
                headJump = true;                           // only a reset (start mark) clears it, never a camera snap
                healthReason = String.format(Locale.US, "Pinpoint HEADING JUMP %.0f deg in %.0f ms - reset on the "
                        + "start mark", Math.toDegrees(turn), dt * 1000);
            }
        }
        if (grace > 0) {
            grace--;
        }
        lastT = t;
        lastRawX = px;
        lastRawY = py;
        lastRawH = ph;
        x = px;
        y = py;
        h = ph;
        // an invalid velocity is NOT "standing still": unhealthy (the shot lead and the camera gates need it)
        velFinite = isFinite(pvx) && isFinite(pvy) && isFinite(omegaRadS);
        vx = velFinite ? pvx : Double.NaN;
        vy = velFinite ? pvy : Double.NaN;
        omega = velFinite ? omegaRadS : Double.NaN;
        if (!velFinite) {
            healthReason = "Pinpoint velocity NaN";
        }
        inField = Math.abs(px - PEDRO_OFFSET_IN) <= FIELD_HALF_IN + FIELD_MARGIN_IN
                && Math.abs(py - PEDRO_OFFSET_IN) <= FIELD_HALF_IN + FIELD_MARGIN_IN;
        if (!inField) {
            healthReason = String.format(Locale.US, "pose (%.0f, %.0f) is outside the field", px, py);
        }
        havePose = true;
        history.add(t, px, py, ph, turretDeg);
    }

    public boolean healthy() {
        return havePose && ready && finite && velFinite && inField && !transJump && !headJump;
    }

    public String healthReason() {
        return healthy() ? "ok" : healthReason;
    }

    /** a camera sighting; an accepted correction is applied to the pose at once (the caller writes the Pinpoint) */
    public Decision onSighting(Sighting s, double now) {
        Decision d = decide(s, now);
        last = d;
        switch (d.verdict) {
            case BLENDED: blended++; lastFixT = now; break;
            case SNAPPED: snapped++; lastFixT = now; break;
            case OUTLIER: outlierCount++; break;
            default:
                rejected++;
                // a snap needs CONSECUTIVE outlier frames: any rejected sighting in between starts the count again
                // (a repeat of the same frame is not a new sighting and does not)
                if (!duplicate) {
                    outliers = 0;
                    lastOutRx = lastOutRy = lastOutFrameT = Double.NaN;
                }
                break;
        }
        if (d.moves()) {
            x += d.dx;
            y += d.dy;
            lastRawX += d.dx;
            lastRawY += d.dy;
            history.shift(d.dx, d.dy);
            grace = WRITE_GRACE_SAMPLES;
            lastWriteT = now;
        }
        return d;
    }

    private Decision decide(Sighting s, double now) {
        duplicate = false;
        if (!havePose || !ready || !finite || !velFinite) {
            return reject("Pinpoint not healthy");
        }
        if (s == null || !isFinite(s.sx) || !isFinite(s.sy) || !isFinite(s.sz) || !isFinite(s.frameT)) {
            return reject("NaN sighting");
        }
        double age = now - s.frameT;
        if (age > MAX_FRAME_AGE_S || age < -PoseHistory.FUTURE_TOL_S) {
            return reject(String.format(Locale.US, "frame age %.0f ms", age * 1000));
        }
        if (now - lastWriteT < WRITE_HOLDOFF_S) {
            return reject("just corrected");
        }
        if (s.tags < MIN_TAGS) {
            return reject("too few tags");
        }
        if (isFinite(s.decisionMargin) && s.decisionMargin < MIN_DECISION_MARGIN) {
            return reject(String.format(Locale.US, "decision margin %.0f", s.decisionMargin));
        }
        double speed = Math.hypot(vx, vy), turnDps = Math.toDegrees(omega);
        if (!isFinite(turretVel)) {
            return reject("turret speed unknown");
        }
        double turVel = turretVel;
        if (speed > MAX_SPEED_IN_S) {
            return reject(String.format(Locale.US, "driving %.0f in/s", speed));
        }
        if (Math.abs(turnDps) > MAX_ROBOT_TURN_DEG_S) {
            return reject(String.format(Locale.US, "turning %.0f deg/s", turnDps));
        }
        if (Math.abs(turVel) > MAX_TURRET_DEG_S) {
            return reject(String.format(Locale.US, "turret %.0f deg/s", turVel));
        }
        if (Math.abs(turnDps + mount.turretSign * turVel) > MAX_CAMERA_YAW_DEG_S) {
            return reject("camera yawing");
        }
        PoseHistory.Sample at = history.at(s.frameT);
        if (at == null) {
            return reject("no pose at frame time");
        }
        if (!isFinite(at.turretDeg)) {
            return reject("turret angle unknown (not zeroed?)");
        }
        // the motion at CAPTURE time (the frame is up to 0.25 s old): from the pose history around the frame
        PoseHistory.Sample before = history.at(s.frameT - CAPTURE_DT_S);
        if (before != null) {
            double capSpeed = Math.hypot(at.x - before.x, at.y - before.y) / CAPTURE_DT_S;
            double capTurn = Math.toDegrees(Math.abs(PoseHistory.wrapPi(at.h - before.h))) / CAPTURE_DT_S;
            if (capSpeed > MAX_SPEED_IN_S) {
                return reject(String.format(Locale.US, "driving %.0f in/s at the frame", capSpeed));
            }
            if (capTurn > MAX_ROBOT_TURN_DEG_S) {
                return reject(String.format(Locale.US, "turning %.0f deg/s at the frame", capTurn));
            }
        }
        double range = CameraGeometry.floorRange(mount, s.sx, s.sy, s.sz);
        if (range < MIN_RANGE_IN || range > MAX_RANGE_IN) {
            return new Decision(Verdict.REJECTED, String.format(Locale.US, "range %.0f in", range), Double.NaN,
                    Double.NaN, Double.NaN, Double.NaN, range, 0, 0);
        }
        double[][] places = cellPlaces(s.red);
        double[] best = null, second = null;
        double bestR = Double.POSITIVE_INFINITY, secondR = Double.POSITIVE_INFINITY;
        for (double[] p : places) {
            double[] m = CameraGeometry.robotFromSighting(mount, s.sx, s.sy, s.sz, at.turretDeg, at.h, p[0], p[1]);
            double r = Math.hypot(m[0] - at.x, m[1] - at.y);
            if (r < bestR) {
                second = best;
                secondR = bestR;
                best = m;
                bestR = r;
            } else if (r < secondR) {
                second = m;
                secondR = r;
            }
        }
        double height = best[2];
        if (!isFinite(best[0]) || !isFinite(best[1]) || !isFinite(height)) {
            return reject("NaN result");
        }
        if (Math.abs(height - CELL_UP_HEIGHT_IN) > CELL_HEIGHT_TOL_IN) {
            return new Decision(Verdict.REJECTED, String.format(Locale.US, "height %.1f in (DOWN CELL?)", height),
                    best[0], best[1], bestR, height, range, 0, 0);
        }
        if (second != null && secondR - bestR < PLACE_MARGIN_IN) {
            return new Decision(Verdict.REJECTED, "ambiguous CELL place", best[0], best[1], bestR, height, range, 0,
                    0);
        }
        double rx = best[0] - at.x, ry = best[1] - at.y;
        if (transJump || bestR > REJECT_IN) {
            // a snap needs SNAP_AFTER consecutive, DISTINCT (newer frame each time), RECENT (each within SNAP_WINDOW_S
            // of the previous) outlier frames that agree
            if (isFinite(lastOutFrameT) && !(s.frameT > lastOutFrameT + 1e-6)) {
                duplicate = true;
                return reject("same frame again");
            }
            boolean recent = isFinite(lastOutFrameT) && s.frameT - lastOutFrameT <= SNAP_WINDOW_S;
            boolean agrees = recent && isFinite(lastOutRx) && Math.hypot(rx - lastOutRx, ry - lastOutRy) <= AGREE_IN;
            outliers = agrees ? outliers + 1 : 1;
            lastOutRx = rx;
            lastOutRy = ry;
            lastOutFrameT = s.frameT;
            if (outliers >= SNAP_AFTER && plausible(best[0], best[1])) {
                outliers = 0;
                lastOutRx = lastOutRy = lastOutFrameT = Double.NaN;
                transJump = false;                         // XY only: a heading jump stays latched
                return new Decision(Verdict.SNAPPED, s.name, best[0], best[1], bestR, height, range, rx, ry);
            }
            return new Decision(Verdict.OUTLIER, s.name + " #" + outliers, best[0], best[1], bestR, height, range, 0,
                    0);
        }
        outliers = 0;
        lastOutRx = lastOutRy = lastOutFrameT = Double.NaN;
        double gain = s.tags >= 2 ? GAIN_MULTI_TAG : GAIN_ONE_TAG;
        double sx = gain * rx, sy = gain * ry, step = Math.hypot(sx, sy);
        if (step > MAX_STEP_IN) {
            sx *= MAX_STEP_IN / step;
            sy *= MAX_STEP_IN / step;
            step = MAX_STEP_IN;
        }
        if (step < MIN_WRITE_IN) {
            sx = 0;
            sy = 0;
        }
        return new Decision(Verdict.BLENDED, s.name, best[0], best[1], bestR, height, range, sx, sy);
    }

    private static Decision reject(String why) {
        return new Decision(Verdict.REJECTED, why, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, 0, 0);
    }

    /** the two places (Pedro x, y) a CELL of this HIVE can be at when UP */
    public static double[][] cellPlaces(boolean red) {
        double sgn = red ? 1 : -1;
        return new double[][]{
                {pedro(sgn * CELL_A_X), pedro(sgn * CELL_A_Y)},
                {pedro(sgn * CELL_B_X), pedro(sgn * CELL_B_Y)}};
    }

    /** a robot centre the robot can really be at (Pedro frame): inside the field, not under the HIVE frame */
    public static boolean plausible(double pedroX, double pedroY) {
        double fx = pedroX - PEDRO_OFFSET_IN, fy = pedroY - PEDRO_OFFSET_IN;
        if (Math.abs(fx) > PLAUSIBLE_EDGE_IN || Math.abs(fy) > PLAUSIBLE_EDGE_IN) {
            return false;
        }
        return !(Math.abs(fx) < HIVE_KEEP_OUT_X_IN && Math.abs(fy) < HIVE_KEEP_OUT_Y_IN);
    }

    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    public double x() {
        return x;
    }

    public double y() {
        return y;
    }

    public double h() {
        return h;
    }

    public double vx() {
        return vx;
    }

    public double vy() {
        return vy;
    }

    public double omega() {
        return omega;
    }

    public double turretDeg() {
        return turretDeg;
    }

    public double lastSampleT() {
        return lastT;
    }

    public int blended() {
        return blended;
    }

    public int snapped() {
        return snapped;
    }

    public int rejected() {
        return rejected;
    }

    public int outliers() {
        return outlierCount;
    }

    /** NaN = no fix yet */
    public double lastFixT() {
        return lastFixT;
    }

    public Decision lastDecision() {
        return last;
    }

    public CameraGeometry.Mount mount() {
        return mount;
    }
}
