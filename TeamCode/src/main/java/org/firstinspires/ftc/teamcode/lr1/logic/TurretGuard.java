package org.firstinspires.ftc.teamcode.lr1.logic;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

/**
 * Turret fault detection (SOFTWARE_PLAN v13, TEST_PLAN T4). Latches until {@link #reset()}:
 * <ul>
 *   <li>ENCODER: |power| >= TURRET_MIN_POWER (0.10) and the encoder moved < 2 ticks for 0.25 s (+ 0.15 s right after
 *       the power came on): unplugged / wrong port. Every deliberate power is >= 0.10 (seek / test friction floor), so
 *       the slow zone (0.15), the component test and aim corrections are watched, but a turret held by friction at
 *       a smaller power (speed-cap reduction) is not a fault;</li>
 *   <li>CURRENT: current > 2.0 A for 0.1 s inside the slow zone, for {@link #ampsFreeS} (0.25 s, acceleration
 *       transients; VERIFY on the robot) anywhere else (review 1 Dec: something pulls - the harness - at every
 *       angle, e.g. with a wrong zero);</li>
 *   <li>LIMIT: measured angle more than 5 deg past a soft limit (wrong zero / lost counts);</li>
 *   <li>JUMP: the encoder moved more than the turret can (400 deg/s x dt + 10 deg) between two updates - a hub /
 *       encoder reset or a bad read; the angle (and the zero) can no longer be trusted.</li>
 * </ul>
 * A fault means power 0 + BRAKE + rumble; the caller shows {@link #reason()}. Pure Java.
 */
public class TurretGuard {
    public enum Fault { NONE, ENCODER, CURRENT, LIMIT, JUMP }

    public static final double OVERRUN_DEG = 5.0;
    public static final double JUMP_DEG_S = 400.0, JUMP_MARGIN_DEG = 10.0;
    /** the current rule outside the slow zone needs this long above the limit */
    public double ampsFreeS = 0.25;

    private Fault fault = Fault.NONE;
    private double encSince = Double.NaN, ampSince = Double.NaN;
    private double encStartTicks = 0, lastT = Double.NaN, lastTicks = Double.NaN;
    private boolean encStartup = false;

    /**
     * @param t      time (s)
     * @param power  power wanted this loop (after {@link TurretMath#limitPower})
     * @param ticks  encoder position
     * @param amps   motor current (NaN = not read)
     * @param deg    angle from the ticks
     * @return the power that may be sent (0 once faulted)
     */
    public double update(double t, double power, double ticks, double amps, double deg) {
        if (fault == Fault.JUMP || fault == Fault.LIMIT) {
            return 0;
        }
        // round 2 N2: JUMP / LIMIT stay watched while CURRENT / ENCODER is latched, and upgrade the fault - a count
        // reset during a stall must never become a "trusted" zero that B can clear
        if (!Double.isNaN(lastTicks) && Double.isFinite(ticks) && t > lastT) {
            double maxTicks = (JUMP_DEG_S * Math.min(0.5, t - lastT) + JUMP_MARGIN_DEG) * TurretMath.TICKS_PER_DEG;
            if (Math.abs(ticks - lastTicks) > maxTicks) {
                fault = Fault.JUMP;
                return 0;
            }
        }
        lastT = t;
        lastTicks = ticks;
        if (deg > TurretMath.MAX_DEG + OVERRUN_DEG || deg < TurretMath.MIN_DEG - OVERRUN_DEG) {
            fault = Fault.LIMIT;
            return 0;
        }
        if (fault != Fault.NONE) {
            return 0;
        }
        if (Math.abs(power) >= LR1Config.TURRET_ENC_FAULT_POWER) {
            if (Double.isNaN(encSince)) {
                encSince = t;
                encStartTicks = ticks;
                encStartup = true;
            } else if (Math.abs(ticks - encStartTicks) >= LR1Config.TURRET_ENC_FAULT_TICKS) {
                encSince = t;
                encStartTicks = ticks;
                encStartup = false;
            } else if (t - encSince >= LR1Config.TURRET_ENC_FAULT_S
                    + (encStartup ? LR1Config.TURRET_ENC_STARTUP_S : 0)) {
                fault = Fault.ENCODER;
                return 0;
            }
        } else {
            encSince = Double.NaN;
        }
        // NaN = not read this loop: keep the timer as it is (reads may be throttled)
        if (!Double.isNaN(amps)) {
            boolean high = amps > LR1Config.TURRET_LIMIT_AMPS;
            double needS = TurretMath.inSlowZone(deg) ? LR1Config.TURRET_LIMIT_AMPS_S : ampsFreeS;
            if (high) {
                if (Double.isNaN(ampSince)) {
                    ampSince = t;
                } else if (t - ampSince >= needS) {
                    fault = Fault.CURRENT;
                    return 0;
                }
            } else {
                ampSince = Double.NaN;
            }
        }
        return power;
    }

    public Fault fault() {
        return fault;
    }

    public boolean faulted() {
        return fault != Fault.NONE;
    }

    public String reason() {
        switch (fault) {
            case ENCODER: return "TURRET ENC: power on but the encoder did not move - check E-TUR (EH enc 2)";
            case CURRENT: return "TURRET CURRENT: > 2 A - harness pulling / turret blocked?";
            case LIMIT: return "TURRET PAST LIMIT: re-zero on the alignment mark";
            case JUMP: return "TURRET ENCODER JUMP: hub / encoder reset - the zero is lost, re-zero on the mark";
            default: return "ok";
        }
    }

    public void reset() {
        fault = Fault.NONE;
        encSince = Double.NaN;
        ampSince = Double.NaN;
        lastT = Double.NaN;
        lastTicks = Double.NaN;
    }
}
