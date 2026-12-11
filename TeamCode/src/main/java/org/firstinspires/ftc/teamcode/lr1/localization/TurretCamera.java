package org.firstinspires.ftc.teamcode.lr1.localization;

import android.util.Size;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * The turret C270 + one AprilTagProcessor (SDK 12 current-game library = BIOBUZZ CELL clusters 30-45). The tags are
 * found on the portal's own thread; {@link #fresh} only picks up the newest results, so the robot loop never waits for
 * a frame. 640x480 (the only size with a built-in C270 calibration), MJPEG, decimation 2, no drawing, live view only
 * when asked (it costs CPU), manual exposure against motion blur.
 *
 * No setCameraPose(): the SDK takes ONE fixed camera pose, but this camera turns with the turret, and the SDK 12
 * BIOBUZZ library has no field positions for the clusters (all 0, identity) - so the SDK robotPose would be wrong
 * anyway. {@link CameraGeometry} does the transform with the turret angle of the frame time.
 */
public class TurretCamera {
    private final AprilTagProcessor tags;
    private final VisionPortal portal;
    private boolean controlsSet = false;
    private String controlsNote = "auto exposure";
    private int lastDetections = 0, lastSingles = 0;
    private double lastFrameT = Double.NaN;
    private long frames = 0;

    public TurretCamera(WebcamName webcam, boolean liveView) {
        tags = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setDrawAxes(false)
                .setDrawCubeProjection(false)
                .setDrawTagOutline(liveView)
                .setDrawTagID(liveView)
                .build();
        tags.setDecimation(LocalizationConfig.DECIMATION);
        portal = new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(new Size(LocalizationConfig.CAM_WIDTH, LocalizationConfig.CAM_HEIGHT))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(liveView)
                .setAutoStopLiveView(true)
                .addProcessor(tags)
                .build();
    }

    /**
     * CELL sightings from frames that arrived since the last call (empty if none). Call once per loop; sets the
     * manual exposure once the camera streams.
     */
    public List<Sighting> fresh(double now) {
        List<Sighting> out = new ArrayList<>();
        if (!controlsSet && streaming()) {
            controlsSet = true;
            controlsNote = applyExposure();
        }
        List<AprilTagDetection> dets = tags.getFreshDetections();
        if (dets == null) {
            return out;
        }
        frames++;
        lastDetections = dets.size();
        lastSingles = 0;
        // SDK 12 cluster detections carry no decision margin; the weakest single tag of the same frame stands in
        // for it (conservative; NaN = no single tags = the gate is skipped)
        double margin = Double.NaN;
        for (AprilTagDetection det : dets) {
            if (det instanceof AprilTagSingleDetection) {
                double m = ((AprilTagSingleDetection) det).decisionMargin;
                margin = Double.isNaN(margin) ? m : Math.min(margin, m);
            }
        }
        for (AprilTagDetection det : dets) {
            if (det instanceof AprilTagSingleDetection) {
                lastSingles++;
                continue;                                   // not a CELL cluster: its pose is not the CELL opening
            }
            if (!(det instanceof AprilTagClusterDetection) || det.ftcPose == null) {
                continue;
            }
            AprilTagClusterDetection c = (AprilTagClusterDetection) det;
            Boolean red = Sighting.redFromName(c.metadata == null ? null : c.metadata.name);
            if (red == null) {
                continue;
            }
            int count = Math.max(1, (int) Math.round(c.percentClusterFound * 4 / 100.0));
            double frameT = det.frameAcquisitionNanoTime > 0 ? det.frameAcquisitionNanoTime * 1e-9
                    : now - LocalizationConfig.DEFAULT_LATENCY_S;
            lastFrameT = frameT;
            out.add(new Sighting(c.metadata.name, red, count, margin, det.ftcPose.x, det.ftcPose.y,
                    det.ftcPose.z, frameT));
        }
        return out;
    }

    private String applyExposure() {
        if (LocalizationConfig.EXPOSURE_MS <= 0) {
            return "auto exposure";
        }
        try {
            ExposureControl e = portal.getCameraControl(ExposureControl.class);
            if (e.getMode() != ExposureControl.Mode.Manual) {
                e.setMode(ExposureControl.Mode.Manual);
            }
            e.setExposure(LocalizationConfig.EXPOSURE_MS, TimeUnit.MILLISECONDS);
            GainControl g = portal.getCameraControl(GainControl.class);
            if (g != null) {
                g.setGain(Math.max(g.getMinGain(), Math.min(g.getMaxGain(), LocalizationConfig.GAIN)));
            }
            return "exposure " + LocalizationConfig.EXPOSURE_MS + " ms, gain " + LocalizationConfig.GAIN;
        } catch (RuntimeException ex) {
            return "exposure not set: " + ex.getMessage();
        }
    }

    /** the camera's VisionPortal (a CameraStreamSource: the web tests show it on FTC Dashboard) */
    public VisionPortal portal() {
        return portal;
    }

    public boolean streaming() {
        return portal.getCameraState() == VisionPortal.CameraState.STREAMING;
    }

    public String state() {
        return String.valueOf(portal.getCameraState());
    }

    public float fps() {
        return portal.getFps();
    }

    /** SDK pose-solve time per tag (ms) */
    public int solveMs() {
        return tags.getPerTagAvgPoseSolveTime();
    }

    public long frames() {
        return frames;
    }

    public int lastDetections() {
        return lastDetections;
    }

    public int lastSingles() {
        return lastSingles;
    }

    public double lastFrameT() {
        return lastFrameT;
    }

    public String controlsNote() {
        return controlsNote;
    }

    public void close() {
        portal.close();
    }
}
