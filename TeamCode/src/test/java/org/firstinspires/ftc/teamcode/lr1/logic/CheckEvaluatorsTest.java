package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.logic.CheckEvaluators.Push;
import org.firstinspires.ftc.teamcode.lr1.logic.CheckResult.Verdict;
import org.firstinspires.ftc.teamcode.lr1.logic.MecanumMix.Motion;
import org.junit.Test;

public class CheckEvaluatorsTest {
    private static final double FREE = 2787;   // 435 RPM motor, ticks/s

    @Test
    public void motorRunPass() {
        CheckResult r = CheckEvaluators.motorRun(0.3, 900, 700, FREE, 0.6, 2.0, 0.5);
        assertEquals(Verdict.PASS, r.verdict);
    }

    @Test
    public void motorRunFailures() {
        assertTrue(CheckEvaluators.motorRun(0.3, 3, 0, FREE, 0.6, 2.0, 0.5).detail.contains("no encoder"));
        assertTrue(CheckEvaluators.motorRun(0.3, -900, -700, FREE, 0.6, 2.0, 0.5).detail.contains("REVERSED"));
        assertTrue(CheckEvaluators.motorRun(-0.3, -900, -700, FREE, 2.6, 2.0, 0.5).detail.contains("current"));
        assertTrue(CheckEvaluators.motorRun(0.3, 300, 200, FREE, 0.6, 2.0, 0.5).detail.contains("slow"));
        assertEquals(Verdict.PASS, CheckEvaluators.motorRun(-0.3, -900, -700, FREE, Double.NaN, 2.0, 0.5).verdict);
        assertEquals(Verdict.SKIP, CheckEvaluators.motorRun(0, 0, 0, FREE, 0, 2, 0.5).verdict);
    }

    @Test
    public void mecanumMixPatterns() {
        assertArrayEquals(new int[]{1, 1, 1, 1}, Motion.FORWARD.signs());
        assertArrayEquals(new int[]{-1, 1, 1, -1}, Motion.LEFT.signs());
        assertArrayEquals(new int[]{1, -1, -1, 1}, Motion.RIGHT.signs());
        assertArrayEquals(new int[]{-1, 1, -1, 1}, Motion.TURN_CCW.signs());
        double[] p = MecanumMix.mix(1, 1, 1);
        double max = 0;
        for (double v : p) {
            max = Math.max(max, Math.abs(v));
        }
        assertEquals(1.0, max, 1e-9);
        assertEquals(-0.3, Motion.BACKWARD.powers(0.3)[0], 1e-9);
    }

    @Test
    public void driveMotionFindsTheWrongWheel() {
        assertEquals(Verdict.PASS, CheckEvaluators.driveMotion(Motion.LEFT, new double[]{-200, 210, 190, -205}).verdict);
        CheckResult r = CheckEvaluators.driveMotion(Motion.LEFT, new double[]{-200, 210, -190, -205});
        assertEquals(Verdict.FAIL, r.verdict);
        assertTrue(r.detail.contains("bl"));
        assertEquals(Verdict.SKIP, CheckEvaluators.driveMotion(Motion.FORWARD,
                new double[]{200, Double.NaN, 200, 200}).verdict);
        assertEquals(Verdict.FAIL, CheckEvaluators.driveMotion(Motion.FORWARD,
                new double[]{200, Double.NaN, 2, 200}).verdict);
    }

    @Test
    public void battery() {
        assertEquals(Verdict.PASS, CheckEvaluators.battery(13.1).verdict);
        assertEquals(Verdict.WARN, CheckEvaluators.battery(12.2).verdict);
        assertEquals(Verdict.FAIL, CheckEvaluators.battery(11.5).verdict);
        assertEquals(Verdict.SKIP, CheckEvaluators.battery(Double.NaN).verdict);
    }

    @Test
    public void hubs() {
        assertEquals(Verdict.PASS, CheckEvaluators.hubs(2, 2, new double[]{12.9, 12.8}).verdict);
        assertEquals(Verdict.FAIL, CheckEvaluators.hubs(1, 2, new double[]{12.9}).verdict);
        assertEquals(Verdict.WARN, CheckEvaluators.hubs(2, 2, new double[]{12.9, 12.0}).verdict);
    }

    @Test
    public void turretLegProgressFailsWhenStuckOrRunningAway() {
        assertEquals(null, CheckEvaluators.turretLegProgress(0.4, 0.0, 30));        // still in the 0.5 s window
        assertEquals(Verdict.FAIL, CheckEvaluators.turretLegProgress(0.5, 3.0, 30).verdict);
        assertEquals(Verdict.FAIL, CheckEvaluators.turretLegProgress(0.6, -8.0, 30).verdict);   // wrong way
        assertEquals(null, CheckEvaluators.turretLegProgress(0.6, -8.0, -60));
        assertEquals(null, CheckEvaluators.turretLegProgress(2.0, 0.5, 3));         // short leg: no progress rule
        assertEquals(Verdict.FAIL, CheckEvaluators.turretLegProgress(1.0, 41.0, 30).verdict);    // overtravel
        assertEquals(null, CheckEvaluators.turretLegProgress(1.0, 39.0, 30));
    }

    @Test
    public void turretMove() {
        assertEquals(Verdict.PASS, CheckEvaluators.turretMove(0.15, 180, 209, 210, 3, 0.8, 2).verdict);
        assertEquals(Verdict.FAIL, CheckEvaluators.turretMove(0.15, 180, 180.2, 210, 3, 0.8, 2).verdict);
        assertEquals(Verdict.FAIL, CheckEvaluators.turretMove(0.15, 180, 150, 210, 3, 0.8, 2).verdict);
        assertEquals(Verdict.FAIL, CheckEvaluators.turretMove(0.15, 180, 200, 210, 3, 0.8, 2).verdict);
        assertEquals(Verdict.FAIL, CheckEvaluators.turretMove(-0.15, 180, 150, 150, 3, 2.5, 2).verdict);
    }

    @Test
    public void shooter() {
        assertEquals(Verdict.PASS, CheckEvaluators.shooterSpinUp(2.1, 4, 1.5, 3, 2600, 2600).verdict);
        assertEquals(Verdict.FAIL, CheckEvaluators.shooterSpinUp(Double.NaN, 4, 1.5, 3, 900, 2600).verdict);
        assertEquals(Verdict.WARN, CheckEvaluators.shooterSpinUp(2.1, 4, 3.5, 3, 2600, 2600).verdict);
    }

    @Test
    public void pinpointStillAndPushes() {
        assertEquals(Verdict.PASS, CheckEvaluators.pinpointStill(true, 1, 0.1).verdict);
        assertEquals(Verdict.FAIL, CheckEvaluators.pinpointStill(false, 0, 0).verdict);
        assertEquals(Verdict.FAIL, CheckEvaluators.pinpointStill(true, 9, 0).verdict);

        assertEquals(Verdict.PASS, CheckEvaluators.pinpointPush(Push.FORWARD, 1010, 20, 1).verdict);
        assertTrue(CheckEvaluators.pinpointPush(Push.FORWARD, -1000, 0, 0).detail.contains("flip the X pod"));
        assertEquals(Verdict.FAIL, CheckEvaluators.pinpointPush(Push.FORWARD, 940, 0, 0).verdict);
        assertEquals(Verdict.FAIL, CheckEvaluators.pinpointPush(Push.FORWARD, 1000, 90, 0).verdict);
        assertEquals(Verdict.WARN, CheckEvaluators.pinpointPush(Push.FORWARD, 1000, 10, 5).verdict);
        assertEquals(Verdict.PASS, CheckEvaluators.pinpointPush(Push.LEFT, -15, 990, 0).verdict);
        assertTrue(CheckEvaluators.pinpointPush(Push.LEFT, 0, -1000, 0).detail.contains("flip the Y pod"));

        assertEquals(Verdict.PASS, CheckEvaluators.pinpointPush(Push.ROTATE, 10, -12, 361).verdict);
        assertEquals(Verdict.PASS, CheckEvaluators.pinpointPush(Push.ROTATE, 10, -12, -359).verdict);   // CW is OK too
        assertTrue(CheckEvaluators.pinpointPush(Push.ROTATE, 80, 0, 360).detail.contains("OFFSETS"));
        assertEquals(Verdict.FAIL, CheckEvaluators.pinpointPush(Push.ROTATE, 0, 0, 340).verdict);
        // wrong offsets: the centre runs around a circle and comes back - the end drift alone looks perfect
        assertEquals(Verdict.FAIL, CheckEvaluators.pinpointPush(Push.ROTATE, 5, -5, 360, 240).verdict);
        assertTrue(CheckEvaluators.pinpointPush(Push.ROTATE, 5, -5, 360, 240).detail.contains("DURING"));
        assertEquals(Verdict.PASS, CheckEvaluators.pinpointPush(Push.ROTATE, 5, -5, 360, 40).verdict);
        assertEquals(Verdict.WARN, CheckEvaluators.pinpointPush(Push.ROTATE, 5, -5, 360, 100).verdict);  // sloppy hand turn
        assertEquals(Verdict.FAIL, CheckEvaluators.pinpointPush(Push.ROTATE, 5, -5, 360, 130).verdict);
    }

    @Test
    public void camera() {
        assertEquals(Verdict.PASS, CheckEvaluators.camera(true, 30).verdict);
        assertEquals(Verdict.WARN, CheckEvaluators.camera(true, 2).verdict);
        assertEquals(Verdict.FAIL, CheckEvaluators.camera(false, 0).verdict);
    }

    @Test
    public void worstOf() {
        CheckResult p = CheckResult.pass("a"), w = CheckResult.warn("b"), f = CheckResult.fail("c");
        assertEquals(Verdict.FAIL, CheckResult.worst(CheckResult.worst(p, f), w).verdict);
        assertEquals("a; a", CheckResult.worst(p, p).detail);
        assertEquals(w, CheckResult.worst(null, w));
        assertFalse(f.passed());
    }

    @Test
    public void motorRunStats() {
        MotorRunStats s = new MotorRunStats(0.4);
        s.start(10.0, 100);
        s.sample(10.2, 150, 9999, 0.5);                  // spin-up: velocity ignored
        s.sample(10.5, 400, 800, 1.2);
        s.sample(10.8, 650, 600, 0.9);
        assertEquals(550, s.deltaTicks(), 1e-9);
        assertEquals(700, s.avgVel(), 1e-9);
        assertEquals(1.2, s.peakAmps(), 1e-9);
        assertEquals(0.8, s.elapsed(10.8), 1e-9);
    }

    @Test
    public void poseMath() {
        double[] d = PoseMath.robotFrameDelta(0, 0, Math.PI / 2, 0, 100);   // facing +y, moved +y = forward
        assertEquals(100, d[0], 1e-9);
        assertEquals(0, d[1], 1e-9);
        d = PoseMath.robotFrameDelta(5, 5, 0, 5, 105);                      // facing +x, moved +y = left
        assertEquals(0, d[0], 1e-9);
        assertEquals(100, d[1], 1e-9);
        PoseMath.Unwrapper u = new PoseMath.Unwrapper();
        for (int i = 0; i <= 72; i++) {
            u.update(PoseMath.wrapPi(Math.toRadians(i * 5.0)));
        }
        assertEquals(360.0, Math.toDegrees(u.total()), 1e-6);
        assertEquals(Math.PI - 0.1, PoseMath.wrapPi(-Math.PI - 0.1), 1e-9);
    }

    @Test
    public void servoPositions() {
        double[] cmd = {0.30, 0.75, 0.30};
        assertEquals(Verdict.PASS, CheckEvaluators.servoPositions(true, cmd, new double[]{0.30, 0.75, 0.30}).verdict);
        assertEquals(Verdict.FAIL, CheckEvaluators.servoPositions(false, cmd, cmd).verdict);
        assertEquals(Verdict.FAIL, CheckEvaluators.servoPositions(true, cmd, new double[]{0.30, Double.NaN, 0.30}).verdict);
        assertEquals(Verdict.FAIL, CheckEvaluators.servoPositions(true, cmd, new double[]{0.30, 0.50, 0.30}).verdict);
        assertEquals(Verdict.SKIP, CheckEvaluators.servoPositions(true, cmd, new double[]{0.30}).verdict);
        assertEquals(Verdict.WARN, CheckEvaluators.commandedOnly(true, "watch it").verdict);
        assertEquals(Verdict.FAIL, CheckEvaluators.commandedOnly(false, "watch it").verdict);
    }
}
