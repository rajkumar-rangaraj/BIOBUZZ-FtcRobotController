package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.junit.Test;

import java.util.Locale;

/**
 * Shooting from the Pedro / Pinpoint pose alone (no camera): DriverMapLogic's turret target and flywheel RPM over a
 * grid of field positions and headings for both alliances, against an independent hand calculation (literal CELL
 * coordinates, atan2 from the turret axis 31.5 mm behind the centre, distance - 42 mm, the shot table typed in by hand,
 * soft limits 10..350), and end to end on SimRobot with shots judged from the flywheel RPM.
 */
public class DriverMapPedroAimTest {
    private static final double AXIS_FWD_IN = (-42.0 + 10.5) / 25.4;
    private static final double TABLE_OFFSET_IN = 42.0 / 25.4;
    // ShotTableData, 2026-11-30 (typed in by hand: a changed table must fail here and be re-checked)
    private static final double[] DIST = {36, 39, 42, 45, 48, 51, 54, 57, 60, 63, 66, 69, 72, 75, 78};
    private static final double[] RPM = {2883, 2738, 2659, 2617, 2597, 2592, 2596, 2608, 2624, 2645, 2669, 2696, 2724,
            2753, 2785};

    private static double handRpm(double d) {
        if (d <= DIST[0]) {
            return RPM[0];
        }
        if (d >= DIST[DIST.length - 1]) {
            return RPM[RPM.length - 1];
        }
        int i = 0;
        while (d > DIST[i + 1]) {
            i++;
        }
        return RPM[i] + (RPM[i + 1] - RPM[i]) * (d - DIST[i]) / (DIST[i + 1] - DIST[i]);
    }

    /** the CELL openings in Pedro inches (field centre (72, 72)); BLUE = RED turned 180 deg about the centre */
    private static double[] literalCell(FieldConstants.Alliance a, FieldConstants.Cell c) {
        if (a == FieldConstants.Alliance.RED) {
            return c == FieldConstants.Cell.AUDIENCE ? new double[]{59.5, 55.0, -90} : new double[]{59.5, 88.5, 90};
        }
        return c == FieldConstants.Cell.AUDIENCE ? new double[]{84.5, 89.0, 90} : new double[]{84.5, 55.5, -90};
    }

    @Test
    public void cellCoordinatesAreTheExpectedNumbers() {
        for (FieldConstants.Alliance a : FieldConstants.Alliance.values()) {
            for (FieldConstants.Cell c : FieldConstants.Cell.values()) {
                double[] w = literalCell(a, c);
                FieldConstants.Pose p = FieldConstants.cell(a, c);
                assertEquals(a + " " + c + " x", w[0], p.x, 1e-9);
                assertEquals(a + " " + c + " y", w[1], p.y, 1e-9);
                assertEquals(a + " " + c + " opening", 0, Math.sin(Math.toRadians(w[2]) - p.headingRad) , 1e-9);
                assertEquals(a + " " + c + " opening", 1, Math.cos(Math.toRadians(w[2]) - p.headingRad), 1e-9);
            }
        }
    }

    @Test
    public void turretAngleAndRpmFromThePoseMatchTheHandCalculation() {
        StringBuilder report = new StringBuilder();
        TeleOpConfig cfg = new TeleOpConfig();
        for (FieldConstants.Alliance a : FieldConstants.Alliance.values()) {
            for (FieldConstants.Cell c : FieldConstants.Cell.values()) {
                double[] cell = literalCell(a, c);
                int poses = 0, outOfRange = 0, tooClose = 0, beyond = 0, offAxis = 0, outLoad = 0, shootable = 0;
                for (double x = 12; x <= 132; x += 12) {
                    for (double y = 12; y <= 132; y += 12) {
                        if (Math.hypot(x - cell[0], y - cell[1]) < 20) {
                            continue;                        // inside / under the HIVE
                        }
                        for (int hDeg = 0; hDeg < 360; hDeg += 30) {
                            poses++;
                            double h = Math.toRadians(hDeg);
                            DriverMapLogic logic = new DriverMapLogic(a, cfg, ShotTable.lr1());
                            logic.setCell(c);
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
                            in.turretDeg = TurretMath.MARK_DEG;
                            in.turretVelDegS = 0;
                            in.idxTicks = 0;
                            in.idxVel = 0;
                            logic.update(in);
                            in.t = 0.02;
                            in.x = true;                     // AIM MODE ON
                            TeleOpLogic.Outputs o = logic.update(in);

                            double ax = x + Math.cos(h) * AXIS_FWD_IN, ay = y + Math.sin(h) * AXIS_FWD_IN;
                            double bearing = Math.toDegrees(Math.atan2(cell[1] - ay, cell[0] - ax) - h);
                            double want = ((bearing % 360) + 360) % 360;
                            want = want >= 180 ? want - 360 : want;  // 13 Dec: signed [-180, 180), HOME = FRONT
                            double dist = Math.hypot(cell[0] - ax, cell[1] - ay) - TABLE_OFFSET_IN;
                            double off = Math.abs(Math.toDegrees(Math.atan2(Math.sin(Math.atan2(ay - cell[1],
                                    ax - cell[0]) - Math.toRadians(cell[2])), Math.cos(Math.atan2(ay - cell[1],
                                    ax - cell[0]) - Math.toRadians(cell[2])))));
                            String at = String.format(Locale.US, "%s %s (%.0f, %.0f) %d deg", a, c, x, y, hDeg);
                            assertEquals(at + " wanted turret angle", want, logic.solver.turretWantedDeg, 1e-6);
                            assertEquals(at + " distance", dist, logic.solver.realDistanceIn, 1e-6);
                            assertEquals(at + " flywheel RPM", handRpm(dist), o.shooterRpm, 1e-6);
                            assertEquals(at + " off-axis", off, logic.solver.offAxisDeg, 1e-6);
                            boolean inRange = want >= -90 && want <= 90;
                            assertEquals(at + " in range", inRange, logic.solver.turretInRange);
                            double target = logic.turretTargetDeg();
                            assertTrue(at + " target inside the soft limits", target >= -90 && target <= 90);
                            String w = o.warnings.toString();
                            assertFalse(at + " blocker shut on the first loop", o.blockerRetract);
                            if (inRange) {
                                assertEquals(at, want, target, 1e-6);
                            } else {
                                outOfRange++;
                                assertTrue(at + " warning", w.contains("OUT OF TURRET RANGE"));
                            }
                            boolean load = cfg.inLoadRange(want);
                            if (inRange && !load) {
                                outLoad++;
                            }
                            if (dist < 36) {
                                tooClose++;
                                assertTrue(at + " too-close warning", w.contains("TOO CLOSE"));
                            } else if (dist > 78) {
                                beyond++;
                                assertTrue(at + " beyond warning", w.contains("beyond the table"));
                            }
                            if (off > 35) {
                                offAxis++;
                                assertTrue(at + " off-axis warning", w.contains("off the CELL axis"));
                            }
                            if (inRange && load && dist >= 36 && off <= 35) {
                                shootable++;
                            }
                        }
                    }
                }
                report.append(String.format(Locale.US, "%s %s CELL: %d poses: %d out of turret range, %d turret outside "
                                + cfg.loadRangeText() + " (turn the robot), %d too close (< 36 in), %d beyond 78 in (clamped RPM, "
                                + "warning), %d more than 35 deg off the CELL axis; %d shootable as they are%n", a, c,
                        poses, outOfRange, outLoad, tooClose, beyond, offAxis, shootable));
                assertTrue(outOfRange > 0 && shootable > 0);
            }
        }
        System.out.print(report);
    }

    @Test
    public void shotsFromSeveralPedroPosesScoreStillAndMoving() {
        // end to end on SimRobot: aim mode from a pose only (no camera), the blocker opens by itself, RB feeds;
        // {dx, dy, dHeading deg, vx in/s} from the start pose (BLUE mirrored)
        double[][] spots = {{0, 0, 0, 0}, {-15, 8, 40, 0}, {18, 2, -20, 0}, {20, 4, 30, 0}, {-10, 0, 0, 6},
                {10, 0, 20, -6}};
        for (FieldConstants.Alliance a : FieldConstants.Alliance.values()) {
            for (double[] sp : spots) {
                DriverMapHarness s = new DriverMapHarness(a, true);
                double sign = a == FieldConstants.Alliance.RED ? 1 : -1;
                s.sim.x += sign * sp[0];
                s.sim.y += sign * sp[1];
                s.sim.h += Math.toRadians(sp[2]);
                s.sim.vx = sign * sp[3];
                s.preload(2);
                s.tap("x");
                s.in.rb = true;
                String at = a + " spot " + java.util.Arrays.toString(sp);
                boolean two = s.runUntil(8, () -> s.sim.fired == 2);
                assertTrue(at + ": 2 shots " + s.out.warnings + s.gateLog + " fired " + s.sim.fired, two);
                assertEquals(at + s.badShots(), "", s.badShots());
                assertTrue(at + s.sim.violations, s.sim.violations.isEmpty());
            }
        }
    }
}
