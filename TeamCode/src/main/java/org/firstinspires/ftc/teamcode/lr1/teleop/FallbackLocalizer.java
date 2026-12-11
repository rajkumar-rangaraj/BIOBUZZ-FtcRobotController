package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.localization.LR1Localizer;

import java.util.Locale;
import java.util.function.Supplier;

/**
 * The TeleOp's localizer with a real fallback (review 4 #4): the primary (fused Pinpoint + AprilTag) is used until it
 * fails - its constructor throws (INIT) or any call throws at run time - then it is closed and the fallback
 * (Pinpoint only) takes over for the rest of the OpMode. The Pinpoint keeps its own pose, so the fallback continues
 * from where the robot is. The loop where it fails reads as unhealthy (NaN pose). A fallback that fails as well stays
 * unhealthy. Pure Java (unit tested with fakes).
 */
public class FallbackLocalizer implements LR1Localizer {
    private final Supplier<LR1Localizer> fallbackFactory;
    private LR1Localizer active;
    /** HOLD A asked for an IMU calibration that has not ended in a healthy pose yet (re-run on the fallback) */
    private boolean fellBack = false, broken = false, calibrating = false;
    private String note = "";

    public FallbackLocalizer(Supplier<LR1Localizer> primary, Supplier<LR1Localizer> fallback) {
        this.fallbackFactory = fallback;
        try {
            active = primary.get();
            if (active == null) {
                fallBack("primary missing");
            }
        } catch (RuntimeException e) {
            fallBack("INIT " + e.getClass().getSimpleName());
        }
    }

    /** true = the fallback is in use */
    public boolean fellBack() {
        return fellBack;
    }

    public LR1Localizer active() {
        return active;
    }

    private void fallBack(String why) {
        if (fellBack) {
            broken = true;                                  // the fallback failed too: stays unhealthy
            note = "fallback failed (" + why + ")";
            return;
        }
        fellBack = true;
        note = "primary failed (" + why + "): Pinpoint only";
        LR1Localizer old = active;
        active = null;
        if (old != null) {
            try {
                old.close();
            } catch (RuntimeException ignored) {
                // dropped anyway
            }
        }
        try {
            active = fallbackFactory.get();
        } catch (RuntimeException e) {
            active = null;
        }
        if (active == null) {
            broken = true;
            note = "primary failed (" + why + "), no fallback";
        } else if (calibrating) {
            calibrateAtStart();                             // the primary died mid-calibration: run it again
        }
    }

    private boolean usable() {
        return active != null && !broken;
    }

    private void failed(RuntimeException e) {
        fallBack("run time " + e.getClass().getSimpleName());
    }

    @Override
    public void update() {
        if (!usable()) {
            return;
        }
        try {
            active.update();
        } catch (RuntimeException e) {
            failed(e);
        }
    }

    private interface D {
        double get();
    }

    private double read(D d) {
        if (!usable()) {
            return Double.NaN;
        }
        try {
            return d.get();
        } catch (RuntimeException e) {
            failed(e);
            return Double.NaN;
        }
    }

    @Override
    public double xIn() {
        return read(() -> active.xIn());
    }

    @Override
    public double yIn() {
        return read(() -> active.yIn());
    }

    @Override
    public double headingRad() {
        return read(() -> active.headingRad());
    }

    @Override
    public double vxInPerS() {
        return read(() -> active.vxInPerS());
    }

    @Override
    public double vyInPerS() {
        return read(() -> active.vyInPerS());
    }

    @Override
    public boolean isHealthy() {
        if (!usable()) {
            return false;
        }
        try {
            boolean h = active.isHealthy();
            if (h) {
                calibrating = false;
            }
            return h;
        } catch (RuntimeException e) {
            failed(e);
            return false;
        }
    }

    @Override
    public String status() {
        String s;
        if (!usable()) {
            s = "NO LOCALIZER";
        } else {
            try {
                s = active.status();
            } catch (RuntimeException e) {
                failed(e);
                s = "status failed";
            }
        }
        return note.isEmpty() ? s : String.format(Locale.US, "!! %s | %s", note, s);
    }

    @Override
    public void resetTo(double xIn, double yIn, double headingRad) {
        if (!usable()) {
            return;
        }
        try {
            active.resetTo(xIn, yIn, headingRad);
        } catch (RuntimeException e) {
            failed(e);
        }
    }

    @Override
    public void resetToStart() {
        if (!usable()) {
            return;
        }
        try {
            active.resetToStart();
        } catch (RuntimeException e) {
            failed(e);
        }
    }

    @Override
    public void calibrateAtStart() {
        if (!usable()) {
            return;
        }
        calibrating = true;
        try {
            active.calibrateAtStart();
        } catch (RuntimeException e) {
            failed(e);
        }
    }

    @Override
    public void close() {
        if (active != null) {
            try {
                active.close();
            } catch (RuntimeException ignored) {
                // never throws
            }
        }
    }
}
