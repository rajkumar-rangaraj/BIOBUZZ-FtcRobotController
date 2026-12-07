package org.firstinspires.ftc.teamcode.lr1.pedro;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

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
        String[] why = {null};
        GatedDrivetrain g = new GatedDrivetrain(fake, () -> why[0]);
        g.drive(new DrivePowers(0.5, 0, 0), false);
        assertEquals(1, fake.drives);
        assertNull(g.refused());
        why[0] = "B pressed";
        g.drive(new DrivePowers(0.5, 0, 0), false);
        assertEquals(1, fake.drives);
        assertEquals(1, fake.stops);
        assertEquals("B pressed", g.refused());
        g.stop();                                    // an intended stop (Pedro idle / halt) is not a refusal
        assertNull(g.refused());
    }
}