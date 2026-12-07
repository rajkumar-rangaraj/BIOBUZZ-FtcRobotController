package org.firstinspires.ftc.teamcode.lr1.pedro;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;

import org.junit.Test;

import java.util.Collections;
import java.util.Map;

public class GatedDrivetrainTest {
    private static final class Fake implements Drivetrain {
        int drives, stops;

        public void drive(DrivePowers p, boolean manual) {
            drives++;
        }

        public double maxScaling(DrivePowers a, DrivePowers b) {
            return 1;
        }

        public void stop() {
            stops++;
        }

        public void stop(boolean brake) {
            stops++;
        }

        public Map<String, Object> debug() {
            return Collections.emptyMap();
        }

        public double interpolateVelocity(double x, double y, double theta) {
            return 0;
        }
    }

    @Test
    public void aBadReadZeroesTheMotorsInsteadOfDriving() {
        Fake fake = new Fake();
        boolean[] ok = {true};
        GatedDrivetrain g = new GatedDrivetrain(fake, () -> ok[0]);
        g.drive(new DrivePowers(0.5, 0, 0), false);
        assertEquals(1, fake.drives);
        assertFalse(g.blocked());
        ok[0] = false;
        g.drive(new DrivePowers(0.5, 0, 0), false);
        assertEquals(1, fake.drives);
        assertEquals(1, fake.stops);
        assertTrue(g.blocked());
    }
}