package org.firstinspires.ftc.teamcode.lr1.logic;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

/**
 * Turret fault detection (SOFTWARE_PLAN v13, TEST_PLAN T4). Latches until {@link #reset()}:
 * <ul>
 *   <li>ENCODER: |power| >= TURRET_MIN_POWER (0.10) and the encoder moved < 2 ticks for 0.25 s (+ 0.15 s right after
 *       the power came on): unplugged / wrong port. Every deliberate power is >= 0.10 (seek / test friction floor), so
 *       the slow zone (0.15), the component test and aim corrections are watched, but a turret held by friction at
 *       a smaller power (speed-cap reduction) is not a fault;</li>
 *   <li>CURRENT: inside the slow zone, current > 2.0 A for 0.1 s (something pulls - the harness);</li>
 *   <li>LIMIT: measured angle more than 5 deg past a soft limit (wrong zero / lost counts).</li>
 * </ul>
 * A fault means power 0 + BRAKE + rumble; the caller shows {@link #reason()}. Pure Java.
 */
public class TurretGuard {
    public enum Fault { NONE, ENCODER, CURRENT, LIMIT }

    public static final double OVERRUN_DEG = 5.0;

    private Fault fault = Fault.NONE;
    private double encSince = Double.NaN, ampSince = Double.NaN;
    private double encStartTicks = 0;
    private boolean encStartup = false;

    /**
     * @param t      time (s)
     * @param power  power commanded last loop (after {@link TurretMath#limitPower})
     * @param ticks  encoder position
     * @param amps   motor current (NaN = not read)
     * @param deg    angle from the ticks
     * @return the power that may be sent (0 once faulted)
     */
    public double update(double t, double power, double ticks, double amps, double deg) {
        if (fault != Fault.NONE) {
            return 0;
        }
        if (deg > TurretMath.MAX_DEG + OVERRUN_DEG || deg < TurretMath.MIN_DEG - OVERRUN_DEG) {
            fault = Fault.LIMIT;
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
        boolean high = !Double.isNaN(amps) && amps > LR1Config.TURRET_LIMIT_AMPS && TurretMath.inSlowZone(deg);
        if (high) {
            if (Double.isNaN(ampSince)) {
                ampSince = t;
            } else if (t - ampSince >= LR1Config.TURRET_LIMIT_AMPS_S) {
                fault = Fault.CURRENT;
                return 0;
            }
        } else {
            ampSince = Double.NaN;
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
            case ENCODER: return "TURRET ENC: power on but the encoder did not move - check E-TUR (CH enc 2)";
            case CURRENT: return "TURRET LIMIT: > 2 A near a soft limit - harness pulling?";
            case LIMIT: return "TURRET PAST LIMIT: re-zero on the alignment mark";
            default: return "ok";
        }
    }

    public void reset() {
        fault = Fault.NONE;
        encSince = Double.NaN;
        ampSince = Double.NaN;
    }
}
