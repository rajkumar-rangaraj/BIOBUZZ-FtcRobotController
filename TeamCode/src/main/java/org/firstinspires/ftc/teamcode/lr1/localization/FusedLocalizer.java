package org.firstinspires.ftc.teamcode.lr1.localization;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Turret;

import java.util.List;
import java.util.Locale;

/**
 * LR1 localizer: the goBILDA Pinpoint (continuous pose + field velocity, Pedro field frame, inches / radians) corrected
 * by AprilTag sightings of the CELL clusters from the turret camera. LOCALIZATION.md explains it.
 *
 * <ul>
 *   <li>The Pinpoint is set up by LR1Hardware (4-bar pods, X +30 mm, Y -174 mm, directions) and read here exactly as
 *       Pedro 3.0.2's PinpointLocalizer does (getPosX/Y INCH, getHeading RADIANS, getVelX/Y = field velocity). The
 *       Pinpoint keeps its pose between OpModes, so a TeleOp after the Pedro AUTO continues from the AUTO pose; without
 *       an AUTO call {@link #resetToStart()} in INIT.</li>
 *   <li>Only THIS class calls pinpoint.update() (once per {@link #update()}).</li>
 *   <li>The fusion logic is {@link FusionCore} (unit-tested). An accepted fix is written back with setPosX / setPosY
 *       (heading untouched; the motion between the read and the write is added), so the Pinpoint continues from the
 *       corrected pose.</li>
 *   <li>No webcam, a camera that fails to open, or no zeroed turret: Pinpoint only (never an exception).</li>
 * </ul>
 */
public class FusedLocalizer implements LR1Localizer {

    /** turret angle source (deg, NaN = unknown / not zeroed) */
    public interface TurretAngle {
        double deg();

        double velDegS();
    }

    private final GoBildaPinpointDriver pinpoint;
    private final TurretAngle turret;
    private AutoField.Alliance alliance;
    private final FusionCore core;
    private TurretCamera camera;
    private String cameraNote;
    private Sighting lastSighting = null;
    private FusionCore.Decision lastDecision = null;
    private double lastDecisionT = Double.NaN;
    private int writes = 0;
    private final ImuCalibrationWait imuCal = new ImuCalibrationWait();

    /**
     * @param turret    the TeleOp's Turret (null = no turret: no camera fixes)
     * @param useCamera false = Pinpoint only (the camera is not even opened)
     * @param liveView  camera preview on the Driver Station (costs CPU: test OpModes only)
     */
    public FusedLocalizer(LR1Hardware hw, Turret turret, AutoField.Alliance alliance, boolean useCamera,
                          boolean liveView) {
        this(hw, turret == null ? null : new TurretAngle() {
            @Override
            public double deg() {
                // 8 Dec bug bash (BB02 #7): an untrusted zero / a faulted turret gives NO angle (FusionCore rejects NaN)
                return turret.zeroTrusted() && !turret.guard().faulted() ? turret.deg() : Double.NaN;
            }

            @Override
            public double velDegS() {
                return turret.velDegS();
            }
        }, alliance, useCamera, liveView);
    }

    public FusedLocalizer(LR1Hardware hw, TurretAngle turret, AutoField.Alliance alliance, boolean useCamera,
                          boolean liveView) {
        this.pinpoint = hw.pinpoint;
        this.turret = turret;
        this.alliance = alliance;
        this.core = FusionCore.standard();
        if (!useCamera) {
            cameraNote = "camera off";
        } else if (hw.webcam == null) {
            cameraNote = "no webcam: Pinpoint only";
        } else {
            try {
                camera = new TurretCamera(hw.webcam, liveView);
                cameraNote = "camera opening";
            } catch (RuntimeException e) {
                camera = null;
                cameraNote = "camera failed: " + e.getMessage();
            }
        }
    }

    private static double now() {
        return System.nanoTime() * 1e-9;
    }

    @Override
    public void update() {
        double t = now();
        if (pinpoint == null) {
            return;
        }
        if (imuCal.pending()) {
            // HOLD A: IMU calibrating - no pose, no fixes until the start pose is written on a READY device
            boolean ready;
            try {
                pinpoint.update();
                ready = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
            } catch (RuntimeException e) {
                ready = false;
            }
            if (imuCal.update(t, ready)) {
                resetToStart();
            }
            return;
        }
        try {
            pinpoint.update();
            boolean ready = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
            double tDeg = turret == null ? Double.NaN : turret.deg();
            double tVel = turret == null ? Double.NaN : turret.velDegS();
            core.onPinpoint(t, pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH),
                    pinpoint.getHeading(AngleUnit.RADIANS), pinpoint.getVelX(DistanceUnit.INCH),
                    pinpoint.getVelY(DistanceUnit.INCH), pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS),
                    ready, tDeg, tVel);
        } catch (RuntimeException e) {
            // an I2C failure must not end the OpMode: this sample is "not a number" = unhealthy
            core.onPinpoint(t, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, false,
                    Double.NaN, Double.NaN);
            return;
        }
        if (camera == null) {
            return;
        }
        try {
            List<Sighting> seen = camera.fresh(t);
            for (Sighting s : seen) {
                FusionCore.Decision d = core.onSighting(s, t);
                lastSighting = s;
                lastDecision = d;
                lastDecisionT = t;
                if (d.moves()) {
                    writePinpoint();
                }
            }
        } catch (RuntimeException e) {
            // review 1 Dec #9: a vision failure at run time drops to Pinpoint only, never stops the TeleOp
            cameraNote = "camera error (" + e.getClass().getSimpleName() + "): Pinpoint only";
            close();
            cameraNote = "camera error (" + e.getClass().getSimpleName() + "): Pinpoint only";
        }
    }

    /** the corrected pose + what the robot moved since the read; heading is left alone */
    private void writePinpoint() {
        double dt = Math.max(0, Math.min(0.1, now() - core.lastSampleT()));
        double x = core.x() + core.vx() * dt, y = core.y() + core.vy() * dt;
        if (Double.isNaN(x) || Double.isNaN(y) || Double.isInfinite(x) || Double.isInfinite(y)) {
            return;
        }
        pinpoint.setPosX(x, DistanceUnit.INCH);
        pinpoint.setPosY(y, DistanceUnit.INCH);
        writes++;
    }

    @Override
    public double xIn() {
        return core.x();
    }

    @Override
    public double yIn() {
        return core.y();
    }

    @Override
    public double headingRad() {
        return core.h();
    }

    @Override
    public double vxInPerS() {
        return core.vx();
    }

    @Override
    public double vyInPerS() {
        return core.vy();
    }

    @Override
    public boolean isHealthy() {
        return pinpoint != null && !imuCal.pending() && core.healthy();
    }

    @Override
    public String status() {
        String pp = pinpoint == null ? "NO PINPOINT" : imuCal.pending() ? "PP IMU CALIBRATING (robot still)"
                : isHealthy() ? "PP ok" : "PP BAD: " + core.healthReason();
        if (camera == null) {
            return pp + " | " + cameraNote;
        }
        double fixAge = now() - core.lastFixT();
        String fix = Double.isNaN(fixAge) ? "no fix yet" : String.format(Locale.US, "fix %.1f s ago", fixAge);
        String lastTxt = lastDecision == null ? "" : " | " + lastDecision;
        return String.format(Locale.US, "%s | CAM %s %.0f fps, %d fixes (%d snaps), %s%s", pp,
                camera.streaming() ? "on" : camera.state(), camera.fps(), core.blended() + core.snapped(),
                core.snapped(), fix, lastTxt);
    }

    @Override
    public void resetTo(double xIn, double yIn, double headingRad) {
        if (pinpoint == null || Double.isNaN(xIn) || Double.isNaN(yIn) || Double.isNaN(headingRad)
                || Double.isInfinite(xIn) || Double.isInfinite(yIn) || Double.isInfinite(headingRad)) {
            return;
        }
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, xIn, yIn, AngleUnit.RADIANS, headingRad));
        core.reset(now(), xIn, yIn, headingRad);
    }

    @Override
    public void resetToStart() {
        double[] p = StartPoses.forAlliance(alliance);
        resetTo(p[0], p[1], p[2]);
    }

    /**
     * INIT HOLD A, robot STILL on the start mark: goBILDA resetPosAndIMU (pods zeroed + IMU recalibrated, ~0.25 s),
     * then - at least 0.3 s later and with the device READY again - setPosition(start pose) ({@link #update}).
     */
    @Override
    public void calibrateAtStart() {
        if (pinpoint == null) {
            return;
        }
        pinpoint.resetPosAndIMU();
        imuCal.start(now());
    }

    /** stop the camera (end of the OpMode, or a vision error); never throws */
    @Override
    public void close() {
        if (camera != null) {
            TurretCamera c = camera;
            camera = null;
            cameraNote = "camera closed";
            try {
                c.close();
            } catch (RuntimeException ignored) {
                // closing a broken portal may throw: the camera is dropped anyway
            }
        }
    }

    // ---- for the test OpMode / logging ----

    public FusionCore core() {
        return core;
    }

    /** null = no camera */
    public TurretCamera camera() {
        return camera;
    }

    public String cameraNote() {
        return cameraNote;
    }

    public Sighting lastSighting() {
        return lastSighting;
    }

    public FusionCore.Decision lastDecision() {
        return lastDecision;
    }

    public double lastDecisionAgeS() {
        return now() - lastDecisionT;
    }

    public int pinpointWrites() {
        return writes;
    }

    /** the start pose {@link #resetToStart()} uses (chosen in INIT) */
    public void setAlliance(AutoField.Alliance a) {
        if (a != null) {
            alliance = a;
        }
    }

    public AutoField.Alliance alliance() {
        return alliance;
    }

    public GoBildaPinpointDriver pinpoint() {
        return pinpoint;
    }
}
