package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.localization.LocalizationConfig;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTableData;
import org.junit.Test;

import java.util.Locale;

/**
 * Shooting from the Pedro / Pinpoint pose alone (no camera): DriverMapLogic's turret target and flywheel RPM over a
 * grid of field positions and headings for both alliances, against an independent hand calculation (atan2 to the
 * CELL from the turret axis, distance - 42 mm, straight-line interpolation of ShotTableData, soft limits 10..350).
 */
public class DriverMapPedroAimTest {
    private static final double AXIS_FWD_IN = (-42.0 + 10.5) / 25.4;   // CAD: turret axis 31.5 mm behind the centre
    private static final double TABLE_OFFSET_IN = 42.0 / 25.4;

    private static double handRpm(double d) {
        double[] x = ShotTableData.DISTANCE_IN, y = ShotTableData.RPM;
        if (d <= x[0]) {
            return y[0];
        }
        if (d >= x[x.length - 1]) {
            return y[y.length - 1];
        }
        int i = 0;
        while (d > x[i + 1]) {
            i++;
        }
        return y[i] + (y[i + 1] - y[i]) * (d - x[i]) / (x[i + 1] - x[i]);
    }

    @Test
    public void turretAngleAndRpmFromThePoseMatchTheHandCalculation() {
        assertEquals(LocalizationConfig.TURRET_AXIS_FWD_IN, AXIS_FWD_IN, 1e-9);
        StringBuilder report = new StringBuilder();
        for (FieldConstants.Alliance a : FieldConstants.Alliance.values()) {
            FieldConstants.Pose cell = FieldConstants.cell(a, FieldConstants.Cell.AUDIENCE);
            int poses = 0, outOfRange = 0, outOfTable = 0;
            for (double x = 12; x <= 132; x += 12) {
                for (double y = 12; y <= 132; y += 12) {
                    if (Math.hypot(x - cell.x, y - cell.y) < 20) {
                        continue;                            // inside / under the HIVE
                    }
                    for (int hDeg = 0; hDeg < 360; hDeg += 30) {
                        poses++;
                        double h = Math.toRadians(hDeg);
                        DriverMapLogic logic = new DriverMapLogic(a, new TeleOpConfig(), ShotTable.lr1());
                        TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
                        in.poseX = x;
                        in.poseY = y;
                        in.heading = h;
                        in.vx = in.vy = 0;
                        in.poseHealthy = true;
                        in.hasTurret = in.hasShooter = in.hasIndexer = in.hasRollers = in.hasKicker = true;
                        in.hasBlocker = in.hasScoop = true;
                        in.turretZeroed = true;
                        in.turretZeroTrusted = true;
                        in.turretDeg = 180;
                        in.turretVelDegS = 0;
                        in.idxTicks = 0;
                        in.idxVel = 0;
                        logic.update(in);
                        in.t = 0.02;
                        in.x = true;                         // AIM MODE ON
                        TeleOpLogic.Outputs o = logic.update(in);

                        double ax = x + Math.cos(h) * AXIS_FWD_IN, ay = y + Math.sin(h) * AXIS_FWD_IN;
                        double bearing = Math.toDegrees(Math.atan2(cell.y - ay, cell.x - ax) - h);
                        double want = ((bearing % 360) + 360) % 360;
                        double dist = Math.hypot(cell.x - ax, cell.y - ay) - TABLE_OFFSET_IN;
                        String at = String.format(Locale.US, "%s (%.0f, %.0f) %d deg", a, x, y, hDeg);
                        assertEquals(at + " wanted turret angle", want, logic.solver.turretWantedDeg, 1e-6);
                        assertEquals(at + " distance", dist, logic.solver.realDistanceIn, 1e-6);
                        assertEquals(at + " flywheel RPM", handRpm(dist), o.shooterRpm, 1e-6);
                        boolean inRange = want >= 10 && want <= 350;
                        assertEquals(at + " in range", inRange, logic.solver.turretInRange);
                        double target = logic.turretTargetDeg();
                        assertTrue(at + " target inside the soft limits", target >= 10 && target <= 350);
                        if (inRange) {
                            assertEquals(at, want, target, 1e-6);
                        } else {
                            outOfRange++;
                            assertTrue(at + " warning", o.warnings.toString().contains("OUT OF TURRET RANGE"));
                            assertFalse(at + " blocker shut", o.blockerRetract);
                        }
                        if (dist < ShotTableData.DISTANCE_IN[0]
                                || dist > ShotTableData.DISTANCE_IN[ShotTableData.DISTANCE_IN.length - 1]) {
                            outOfTable++;
                            if (inRange) {
                                assertTrue(at + " table warning", o.warnings.toString().contains("outside the shot table"));
                            }
                        }
                    }
                }
            }
            report.append(String.format(Locale.US, "%s: %d poses, %d out of turret range (%.1f %%), %d outside the "
                    + "shot table %.0f..%.0f in (clamped RPM, warning)%n", a, poses, outOfRange, 100.0 * outOfRange / poses,
                    outOfTable, ShotTableData.DISTANCE_IN[0],
                    ShotTableData.DISTANCE_IN[ShotTableData.DISTANCE_IN.length - 1]));
            assertTrue(outOfRange > 0);
        }
        System.out.print(report);
    }

    @Test
    public void shotsFromSeveralPedroPosesLandOnTheCell() {
        // end to end on SimRobot: aim mode from a pose only (no camera), the blocker opens by itself, RB feeds
        double[][] spots = {{0, 0, 0}, {-15, 8, 40}, {12, 14, -35}, {20, 4, 70}};   // offsets from the start (in, deg)
        for (FieldConstants.Alliance a : FieldConstants.Alliance.values()) {
            for (double[] sp : spots) {
                DriverMapHarness s = new DriverMapHarness(a, true);
                double sign = a == FieldConstants.Alliance.RED ? 1 : -1;
                s.sim.x += sign * sp[0];
                s.sim.y += sign * sp[1];
                s.sim.h += Math.toRadians(sp[2]);
                s.preload(2);
                s.tap("x");
                s.in.rb = true;
                String at = a + " spot " + java.util.Arrays.toString(sp);
                assertTrue(at + ": 2 shots", s.runUntil(8, () -> s.sim.fired == 2));
                FieldConstants.Pose cell = FieldConstants.cell(a, FieldConstants.Cell.AUDIENCE);
                for (double[] p : s.sim.landings) {
                    double miss = Math.hypot(p[0] - cell.x, p[1] - cell.y);
                    assertTrue(at + ": lands " + miss + " in from the CELL", miss < 2.5);
                }
                assertTrue(at + s.sim.violations, s.sim.violations.isEmpty());
            }
        }
    }
}
