package org.firstinspires.ftc.teamcode.lr1.logic;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

/**
 * PASS / FAIL rules of LR1ComponentTest and LR1AutoCheck, kept here (pure Java) so they are unit tested and the same
 * in both OpModes.
 */
public final class CheckEvaluators {
    private CheckEvaluators() {
    }

    /** fewer encoder counts than this during a run = no encoder (cable unplugged / wrong port) */
    public static final int MIN_TICKS = 10;

    /**
     * One timed motor run.
     *
     * @param power         commanded power (sign = direction)
     * @param deltaTicks    encoder change over the run
     * @param avgVel        mean velocity after spin-up (ticks/s)
     * @param freeTicksPerS motor free speed at power 1 (ticks/s)
     * @param peakAmps      highest current seen (NaN = not read)
     * @param maxAmps       current limit for a free-running mechanism
     * @param minSpeedFrac  speed must reach this fraction of |power| x free speed
     */
    public static CheckResult motorRun(double power, double deltaTicks, double avgVel, double freeTicksPerS,
                                       double peakAmps, double maxAmps, double minSpeedFrac) {
        if (power == 0) {
            return CheckResult.skip("power 0");
        }
        if (Math.abs(deltaTicks) < MIN_TICKS) {
            return CheckResult.fail("no encoder counts (%.0f): encoder cable unplugged / wrong port, or motor not turning",
                    deltaTicks);
        }
        if (Math.signum(deltaTicks) != Math.signum(power)) {
            return CheckResult.fail("encoder sign REVERSED (power %+.2f -> %+.0f ticks): flip the direction in "
                    + "LR1Hardware (never swap wires)", power, deltaTicks);
        }
        if (!Double.isNaN(peakAmps) && peakAmps > maxAmps) {
            return CheckResult.fail("current %.2f A > %.2f A: binding / stalled / rubbing", peakAmps, maxAmps);
        }
        double expected = Math.abs(power) * freeTicksPerS;
        double frac = expected > 0 ? Math.abs(avgVel) / expected : 0;
        if (frac < minSpeedFrac) {
            return CheckResult.fail("slow: %.0f t/s = %.0f%% of %.0f expected (min %.0f%%): friction / binding / low battery",
                    Math.abs(avgVel), 100 * frac, expected, 100 * minSpeedFrac);
        }
        return CheckResult.pass("%+.0f ticks, %.0f t/s (%.0f%% of free), %s", deltaTicks, avgVel, 100 * frac,
                Double.isNaN(peakAmps) ? "current not read" : String.format(java.util.Locale.US, "peak %.2f A", peakAmps));
    }

    /**
     * Drive test: each wheel must turn the way the mecanum mix says.
     *
     * @param motion  what the robot was asked to do
     * @param deltas  encoder change per wheel {FL, FR, BL, BR}; NaN = wheel not configured
     */
    public static CheckResult driveMotion(MecanumMix.Motion motion, double[] deltas) {
        int[] want = motion.signs();
        CheckResult r = null;
        for (int i = 0; i < want.length; i++) {
            String w = MecanumMix.WHEELS[i];
            double d = deltas[i];
            if (Double.isNaN(d)) {
                r = CheckResult.worst(r, CheckResult.skip("%s missing", w));
            } else if (Math.abs(d) < MIN_TICKS) {
                r = CheckResult.worst(r, CheckResult.fail("%s no counts", w));
            } else if ((int) Math.signum(d) != want[i]) {
                r = CheckResult.worst(r, CheckResult.fail("%s turns the WRONG way (%+.0f)", w, d));
            }
        }
        return r == null ? CheckResult.pass("%s: all 4 wheels correct", motion) : r;
    }

    public static CheckResult battery(double volts) {
        if (Double.isNaN(volts)) {
            return CheckResult.skip("no voltage sensor");
        }
        if (volts >= 12.5) {
            return CheckResult.pass("%.2f V", volts);
        }
        if (volts >= 12.0) {
            return CheckResult.warn("%.2f V: charge before a match (>= 12.5 V)", volts);
        }
        return CheckResult.fail("%.2f V: battery flat - swap it", volts);
    }

    /**
     * @param hubs      hubs found
     * @param expected  hubs the robot needs (2)
     * @param volts     input voltage per hub
     */
    public static CheckResult hubs(int hubs, int expected, double[] volts) {
        if (hubs < expected) {
            return CheckResult.fail("%d of %d hubs: Expansion Hub not seen - RS485 cable / address / power", hubs, expected);
        }
        double min = Double.MAX_VALUE, max = -Double.MAX_VALUE;
        for (double v : volts) {
            min = Math.min(min, v);
            max = Math.max(max, v);
        }
        if (volts.length > 1 && max - min > 0.5) {
            return CheckResult.warn("hub input voltages differ by %.2f V: XT30 joint loose?", max - min);
        }
        return CheckResult.pass("%d hubs, %.2f .. %.2f V", hubs, min, max);
    }

    /**
     * Turret component-test leg watchdog, called every loop: after TEST_TURRET_PROGRESS_S the turret must have moved
     * TEST_TURRET_MIN_PROGRESS_DEG toward the target (legs shorter than twice that are not judged on progress), and it
     * may never travel more than the leg + TEST_TURRET_OVERTRAVEL_DEG. null = fine so far.
     *
     * @param elapsedS  time since the leg started
     * @param movedDeg  signed travel since the leg started
     * @param legDeg    signed travel the leg asks for (target - start)
     */
    public static CheckResult turretLegProgress(double elapsedS, double movedDeg, double legDeg) {
        double toward = Math.signum(legDeg) * movedDeg;
        double need = LR1Config.TEST_TURRET_MIN_PROGRESS_DEG;
        if (Math.abs(legDeg) >= 2 * need && elapsedS >= LR1Config.TEST_TURRET_PROGRESS_S && toward < need) {
            return CheckResult.fail("turret moved only %.1f deg toward the target in %.1f s (need %.1f): stuck / "
                    + "encoder E-TUR / direction", toward, elapsedS, need);
        }
        if (Math.abs(movedDeg) > Math.abs(legDeg) + LR1Config.TEST_TURRET_OVERTRAVEL_DEG) {
            return CheckResult.fail("turret travelled %.1f deg on a %.1f deg leg: overshoot / runaway", movedDeg,
                    legDeg);
        }
        return null;
    }

    /** turret swing: reached the target within tolerance, encoder sign right, current low */
    public static CheckResult turretMove(double power, double startDeg, double endDeg, double targetDeg, double tolDeg,
                                         double peakAmps, double maxAmps) {
        double moved = endDeg - startDeg;
        if (Math.abs(moved) < 1.0) {
            return CheckResult.fail("turret did not move (%.1f deg): encoder E-TUR or motor M-TUR", moved);
        }
        if (Math.signum(moved) != Math.signum(power)) {
            return CheckResult.fail("+power moved the angle DOWN: reverse the turret in LR1Hardware");
        }
        if (!Double.isNaN(peakAmps) && peakAmps > maxAmps) {
            return CheckResult.fail("current %.2f A > %.2f A: rubbing / harness", peakAmps, maxAmps);
        }
        if (Math.abs(endDeg - targetDeg) > tolDeg) {
            return CheckResult.fail("stopped at %.1f deg, target %.1f (tol %.1f)", endDeg, targetDeg, tolDeg);
        }
        return CheckResult.pass("%.1f -> %.1f deg (target %.1f)", startDeg, endDeg, targetDeg);
    }

    /** flywheel spin-up to a target: ready within the time, current low */
    public static CheckResult shooterSpinUp(double readyAfterS, double maxS, double peakAmps, double maxAmps,
                                            double finalRpm, double targetRpm) {
        if (Double.isNaN(readyAfterS)) {
            return CheckResult.fail("not ready in %.1f s (%.0f of %.0f RPM): belt / encoder E-SHO / direction",
                    maxS, finalRpm, targetRpm);
        }
        if (readyAfterS > maxS) {
            return CheckResult.fail("ready after %.2f s > %.1f s", readyAfterS, maxS);
        }
        if (!Double.isNaN(peakAmps) && peakAmps > maxAmps) {
            return CheckResult.warn("ready in %.2f s but %.2f A > %.2f A at speed", readyAfterS, peakAmps, maxAmps);
        }
        return CheckResult.pass("%.0f RPM ready in %.2f s", targetRpm, readyAfterS);
    }

    /** Pinpoint standing still: status READY, the pose must not wander */
    public static CheckResult pinpointStill(boolean ready, double driftMm, double driftDeg) {
        if (!ready) {
            return CheckResult.fail("status not READY: I2C 0 cable / pods unplugged / still calibrating");
        }
        if (driftMm > 5.0 || driftDeg > 0.5) {
            return CheckResult.fail("drift %.1f mm / %.2f deg while still (robot moving? IMU not calibrated?)",
                    driftMm, driftDeg);
        }
        return CheckResult.pass("still: drift %.1f mm / %.2f deg", driftMm, driftDeg);
    }

    public enum Push { FORWARD, LEFT, ROTATE }

    public static final double PUSH_DISTANCE_MM = 1000.0;
    public static final double PUSH_DIST_TOL_MM = 30.0;    // 3 % of 1 m (tape + hand push)
    public static final double PUSH_SIDE_TOL_MM = 60.0;    // hand pushes are never perfectly straight
    public static final double PUSH_HEADING_TOL_DEG = 3.0;
    public static final double ROTATE_TOL_DEG = 3.0;
    public static final double ROTATE_DRIFT_TOL_MM = 50.0;
    /**
     * Largest distance from the start point DURING the 360 deg turn. Wrong pod offsets make the reported centre run
     * around a circle and come back, so the end drift alone can hide them (they cancel over a full turn). A hand turn
     * is never exactly about the centre: above WARN = turn more carefully / suspect offsets, above MAX = FAIL.
     */
    public static final double ROTATE_WARN_DEV_MM = 75.0;
    public static final double ROTATE_MAX_DEV_MM = 120.0;

    /** {@link #pinpointPush(Push, double, double, double, double)} without the during-the-turn deviation */
    public static CheckResult pinpointPush(Push kind, double dxMm, double dyMm, double dHeadingDeg) {
        return pinpointPush(kind, dxMm, dyMm, dHeadingDeg, Double.NaN);
    }

    /**
     * Guided Pinpoint check (LR1PinpointTest). Robot-frame change since the start: dx forward, dy left (mm);
     * dHeading = unwrapped rotation (deg, CCW +); maxDevMm = largest position change from the start seen during the
     * check (ROTATE; NaN = not tracked).
     */
    public static CheckResult pinpointPush(Push kind, double dxMm, double dyMm, double dHeadingDeg, double maxDevMm) {
        switch (kind) {
            case FORWARD:
                return straightPush("X", "forward", dxMm, dyMm, dHeadingDeg);
            case LEFT:
                return straightPush("Y", "left", dyMm, dxMm, dHeadingDeg);
            default:
                double err = Math.abs(dHeadingDeg) - 360.0;
                double drift = Math.hypot(dxMm, dyMm);
                if (Math.abs(err) > ROTATE_TOL_DEG) {     // either direction counts: |rotation| must be 360
                    return CheckResult.fail("turned %.1f deg, expected 360 +- %.0f (turn exactly to the tape mark)",
                            dHeadingDeg, ROTATE_TOL_DEG);
                }
                if (drift > ROTATE_DRIFT_TOL_MM) {
                    return CheckResult.fail("position moved %.0f mm during the spin: pod OFFSETS wrong "
                            + "(X pod +30 mm / Y pod -174 mm) or robot not turned about its centre", drift);
                }
                if (!Double.isNaN(maxDevMm) && maxDevMm > ROTATE_MAX_DEV_MM) {
                    return CheckResult.fail("position wandered up to %.0f mm DURING the spin (end drift %.0f mm): pod "
                            + "OFFSETS wrong (X pod +30 mm / Y pod -174 mm) or not turned about the centre",
                            maxDevMm, drift);
                }
                if (!Double.isNaN(maxDevMm) && maxDevMm > ROTATE_WARN_DEV_MM) {
                    return CheckResult.warn("360 turn OK but up to %.0f mm away during it (> %.0f): turn about the "
                            + "centre and repeat; if it stays high, check the pod offsets", maxDevMm, ROTATE_WARN_DEV_MM);
                }
                return CheckResult.pass("360 turn: %.1f deg, drift %.0f mm%s", dHeadingDeg, drift,
                        Double.isNaN(maxDevMm) ? "" : String.format(java.util.Locale.US, ", max %.0f mm during", maxDevMm));
        }
    }

    private static CheckResult straightPush(String pod, String dir, double along, double across, double dh) {
        if (along < -PUSH_DISTANCE_MM / 2) {
            return CheckResult.fail("%s went DOWN (%.0f mm) for a %s push: flip the %s pod direction", pod, along, dir, pod);
        }
        if (Math.abs(along - PUSH_DISTANCE_MM) > PUSH_DIST_TOL_MM) {
            return CheckResult.fail("%.0f mm %s, expected %.0f +- %.0f: pod type / resolution, or the push length",
                    along, dir, PUSH_DISTANCE_MM, PUSH_DIST_TOL_MM);
        }
        if (Math.abs(across) > PUSH_SIDE_TOL_MM) {
            return CheckResult.fail("%.0f mm sideways during a %s push (> %.0f)", across, dir, PUSH_SIDE_TOL_MM);
        }
        if (Math.abs(dh) > PUSH_HEADING_TOL_DEG) {
            return CheckResult.warn("%.0f mm %s OK but the heading changed %.1f deg (push straighter)", along, dir, dh);
        }
        return CheckResult.pass("%.0f mm %s, %.0f mm sideways, %.1f deg", along, dir, across, dh);
    }

    /**
     * Position servo (goBILDA 25-2: no position feedback). PASS = PWM on and the hub took every commanded position;
     * the person running the test still has to SEE it move (the detail says so).
     *
     * @param pwmOn     the servo port's PWM is enabled
     * @param commanded positions sent, in order
     * @param reported  Servo.getPosition() read back after each command (NaN = never set)
     */
    public static CheckResult servoPositions(boolean pwmOn, double[] commanded, double[] reported) {
        if (!pwmOn) {
            return CheckResult.fail("PWM is OFF on this port: the servo is limp");
        }
        if (commanded.length == 0 || reported.length != commanded.length) {
            return CheckResult.skip("not run");
        }
        for (int i = 0; i < commanded.length; i++) {
            if (Double.isNaN(reported[i]) || Math.abs(reported[i] - commanded[i]) > 0.01) {
                return CheckResult.fail("position %.3f commanded, hub reports %.3f: wrong device type in the config?",
                        commanded[i], reported[i]);
            }
        }
        StringBuilder sb = new StringBuilder();
        for (double c : commanded) {
            sb.append(sb.length() == 0 ? "" : " -> ").append(String.format(java.util.Locale.US, "%.2f", c));
        }
        return CheckResult.pass("%s sent; no feedback - WATCH that it moved and stopped at both ends", sb);
    }

    /** a device with no sensor (kicker CR servo): it can only be commanded; a person must confirm it moved */
    public static CheckResult commandedOnly(boolean pwmOn, String watch) {
        if (!pwmOn) {
            return CheckResult.fail("PWM is OFF on this port");
        }
        return CheckResult.warn("no sensor: %s", watch);
    }

    /** camera: streaming within the time and a usable frame rate */
    public static CheckResult camera(boolean streaming, double fps) {
        if (!streaming) {
            return CheckResult.fail("camera not streaming: USB cable / 'Webcam 1' in the config");
        }
        if (fps < 5.0) {
            return CheckResult.warn("streaming but only %.1f fps", fps);
        }
        return CheckResult.pass("streaming, %.1f fps", fps);
    }
}
