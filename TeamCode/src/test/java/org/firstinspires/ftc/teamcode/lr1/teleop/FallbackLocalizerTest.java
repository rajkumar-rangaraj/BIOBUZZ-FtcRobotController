package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.localization.ImuCalibrationWait;
import org.firstinspires.ftc.teamcode.lr1.localization.LR1Localizer;
import org.junit.Test;

public class FallbackLocalizerTest {
    static class Fake implements LR1Localizer {
        boolean throwOnUpdate = false, closed = false;
        int updates = 0, calibrations = 0;
        final double x;

        Fake(double x) {
            this.x = x;
        }

        @Override
        public void update() {
            if (throwOnUpdate) {
                throw new IllegalStateException("vision died");
            }
            updates++;
        }

        @Override
        public double xIn() {
            return x;
        }

        @Override
        public double yIn() {
            return 10;
        }

        @Override
        public double headingRad() {
            return 0;
        }

        @Override
        public double vxInPerS() {
            return 0;
        }

        @Override
        public double vyInPerS() {
            return 0;
        }

        @Override
        public boolean isHealthy() {
            return calibrations == 0 || updates > 1;
        }

        @Override
        public String status() {
            return "fake " + x;
        }

        @Override
        public void resetTo(double xIn, double yIn, double headingRad) {
        }

        @Override
        public void resetToStart() {
        }

        @Override
        public void calibrateAtStart() {
            calibrations++;
            updates = 0;
        }

        @Override
        public void close() {
            closed = true;
        }
    }

    @Test
    public void aPrimaryThatCannotBeBuiltFallsBackAtInit() {
        Fake pinpoint = new Fake(2);
        FallbackLocalizer loc = new FallbackLocalizer(() -> {
            throw new IllegalStateException("no portal");
        }, () -> pinpoint);
        assertTrue(loc.fellBack());
        assertSame(pinpoint, loc.active());
        loc.update();
        assertEquals(2, loc.xIn(), 0);
        assertTrue(loc.status().contains("Pinpoint only"));
    }

    @Test
    public void aRunTimeFailureClosesThePrimaryAndTheFallbackTakesOver() {
        Fake fused = new Fake(1), pinpoint = new Fake(2);
        FallbackLocalizer loc = new FallbackLocalizer(() -> fused, () -> pinpoint);
        loc.update();
        assertEquals(1, loc.xIn(), 0);
        assertFalse(loc.fellBack());
        fused.throwOnUpdate = true;
        loc.update();
        assertTrue(loc.fellBack());
        assertTrue(fused.closed);
        loc.update();
        assertTrue(loc.isHealthy());
        assertEquals(2, loc.xIn(), 0);
        loc.close();
        assertTrue(pinpoint.closed);
    }

    @Test
    public void aCalibrationCutShortByTheFailureIsRunAgainOnTheFallback() {
        Fake fused = new Fake(1), pinpoint = new Fake(2);
        FallbackLocalizer loc = new FallbackLocalizer(() -> fused, () -> pinpoint);
        loc.calibrateAtStart();
        assertEquals(1, fused.calibrations);
        fused.throwOnUpdate = true;
        loc.update();
        assertEquals(1, pinpoint.calibrations);
    }

    @Test
    public void imuCalibrationWritesThePoseOnceAfterTheWaitAndReady() {
        ImuCalibrationWait w = new ImuCalibrationWait();
        assertFalse(w.update(0, true));
        w.start(1.0);
        assertTrue(w.pending());
        assertFalse("READY right after the command is not the end", w.update(1.1, true));
        assertFalse("calibrating", w.update(1.35, false));
        assertTrue(w.update(1.4, true));
        assertFalse(w.pending());
        assertFalse(w.update(1.5, true));
    }
}
