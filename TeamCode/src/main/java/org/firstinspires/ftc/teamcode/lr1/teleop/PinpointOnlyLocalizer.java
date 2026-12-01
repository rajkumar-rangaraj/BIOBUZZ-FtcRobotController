package org.firstinspires.ftc.teamcode.lr1.teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.lr1.localization.ImuCalibrationWait;
import org.firstinspires.ftc.teamcode.lr1.localization.LR1Localizer;

import java.util.Locale;

/**
 * The TeleOp's fallback {@link LR1Localizer} (LocalizerProvider: when the fused localizer fails at INIT or at run time):
 * the goBILDA Pinpoint alone (configured by LR1Hardware.configurePinpoint, Pedro field frame in inches / radians), no AprilTags.
 * Healthy = Pinpoint configured, status READY, finite pose, no latched jump ({@link PoseGuard}). Velocities are the
 * filtered derivative of the accepted pose (field frame). The Pinpoint keeps its pose across OpModes; nothing here
 * resets it unless asked ({@link #resetToStart}, {@link #resetTo}, {@link #calibrateAtStart}).
 */
public class PinpointOnlyLocalizer implements LR1Localizer {
    private final GoBildaPinpointDriver pinpoint;
    private final FieldConstants.Pose start;
    private final PoseGuard guard = new PoseGuard();
    private final RateEstimator vx = new RateEstimator(0.06, false), vy = new RateEstimator(0.06, false);
    private boolean healthy = false, ready = false;
    private String why = "not updated yet";
    private final ImuCalibrationWait imuCal = new ImuCalibrationWait();
    private int sets = 0;

    public PinpointOnlyLocalizer(GoBildaPinpointDriver pinpoint, FieldConstants.Pose start) {
        this.pinpoint = pinpoint;
        this.start = start;
    }

    private static double now() {
        return System.nanoTime() / 1e9;
    }

    @Override
    public void update() {
        double t = now();
        if (pinpoint == null) {
            healthy = false;
            why = "Pinpoint not configured";
            return;
        }
        double x, y, h;
        try {
            pinpoint.update();
            ready = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
            x = pinpoint.getPosX(DistanceUnit.INCH);
            y = pinpoint.getPosY(DistanceUnit.INCH);
            h = pinpoint.getHeading(AngleUnit.RADIANS);
        } catch (RuntimeException e) {
            healthy = false;
            ready = false;
            why = "Pinpoint read failed";
            return;
        }
        // after an IMU calibration the start pose is written once the device is READY again
        if (imuCal.update(t, ready)) {
            resetTo(start.x, start.y, start.headingRad);
            return;
        }
        if (imuCal.pending()) {
            healthy = false;
            why = "IMU calibrating (robot still)";
            return;
        }
        if (!ready) {
            healthy = false;
            why = "Pinpoint " + pinpoint.getDeviceStatus();
            return;
        }
        boolean ok = guard.accept(t, x, y, h);
        if (ok) {
            vx.update(t, x);
            vy.update(t, y);
        }
        healthy = ok && !guard.latched() && insideField(guard.x(), guard.y());
        why = guard.latched() ? "POSE JUMPED - reset on the start mark (L3 + R3)" : !ok ? "glitch rejected"
                : !insideField(guard.x(), guard.y()) ? "pose outside the field (not set?)" : "ok";
    }

    /** the robot centre cannot be more than 2 in outside the field walls (Pedro 0..144) */
    static boolean insideField(double x, double y) {
        return Math.abs(x - FieldConstants.CENTRE_IN) <= 72.0 && Math.abs(y - FieldConstants.CENTRE_IN) <= 72.0;
    }

    @Override
    public double xIn() {
        return guard.x();
    }

    @Override
    public double yIn() {
        return guard.y();
    }

    @Override
    public double headingRad() {
        return guard.h();
    }

    @Override
    public double vxInPerS() {
        return vx.rate();
    }

    @Override
    public double vyInPerS() {
        return vy.rate();
    }

    @Override
    public boolean isHealthy() {
        return healthy;
    }

    @Override
    public String status() {
        return String.format(Locale.US, "Pinpoint-only (no tags): %s, %s, glitches %d, pose sets %d",
                ready ? "READY" : "not ready", why, guard.glitches(), sets);
    }

    @Override
    public void resetTo(double xIn, double yIn, double headingRad) {
        if (pinpoint == null || !Double.isFinite(xIn) || !Double.isFinite(yIn) || !Double.isFinite(headingRad)) {
            return;
        }
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, xIn, yIn, AngleUnit.RADIANS, headingRad));
        guard.reset(now(), xIn, yIn, headingRad);
        vx.reset();
        vy.reset();
        sets++;
    }

    @Override
    public void resetToStart() {
        resetTo(start.x, start.y, start.headingRad);
    }

    /**
     * INIT, robot STILL on the start mark: recalibrate the IMU and zero the pods, then (once READY, >= 0.3 s later)
     * set the start pose. Unhealthy until then.
     */
    @Override
    public void calibrateAtStart() {
        if (pinpoint == null) {
            return;
        }
        pinpoint.resetPosAndIMU();
        imuCal.start(now());
        healthy = false;
    }
}
