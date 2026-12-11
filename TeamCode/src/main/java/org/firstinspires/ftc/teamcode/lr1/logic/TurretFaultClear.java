package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * Team decision (review 4 #2): which latched turret faults the driver may clear with B during a match. Pure Java.
 * <ul>
 *   <li>CURRENT: only while the turret zero is still trusted (zeroed, TurretZeroMemory valid, so no JUMP / LIMIT
 *       since the zero) and at most {@link #MAX_CLEARS} times per OpMode run - then pit only;</li>
 *   <li>ENCODER, LIMIT, JUMP: pit only (START re-zero mode). ENCODER is NOT clearable by B: nothing on the robot can
 *       prove the count was kept while the motor was powered and the encoder did not count (no absolute turret
 *       sensor; an unplugged encoder keeps its last count, so a "continuous" reading looks exactly like a glitch).</li>
 * </ul>
 */
public class TurretFaultClear {
    public static final int MAX_CLEARS = 2;

    private int used = 0;

    /** null = B may clear this fault now; else why not (for the screen) */
    public String refusal(TurretGuard.Fault fault, boolean zeroTrusted) {
        if (fault == null || fault == TurretGuard.Fault.NONE) {
            return "no turret fault";
        }
        if (fault != TurretGuard.Fault.CURRENT) {
            return "TURRET " + fault + ": pit only (START, turn onto the mark, HOLD Y)";
        }
        if (!zeroTrusted) {
            return "TURRET CURRENT: the zero is not trusted - pit only (START re-zero)";
        }
        if (used >= MAX_CLEARS) {
            return "TURRET CURRENT: " + MAX_CLEARS + " clears used - pit only (START re-zero)";
        }
        return null;
    }

    /** B cleared a fault: one clear used */
    public void use() {
        used++;
    }

    /** round 2 N4: the turret refused the clear after all - give the clear back */
    public void refund() {
        used = Math.max(0, used - 1);
    }

    public int remaining() {
        return Math.max(0, MAX_CLEARS - used);
    }
}
