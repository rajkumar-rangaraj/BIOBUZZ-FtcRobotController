package org.firstinspires.ftc.teamcode.lr1.logic;

import java.util.concurrent.locks.LockSupport;
import java.util.function.DoubleSupplier;

/**
 * Waits for the end of an OpMode that must not be cut short by the STOP interrupt (SDK: STOP interrupts the OpMode
 * thread, so {@code Thread.sleep} throws at once and Lynx writes may be skipped while the flag is set). Every pause
 * clears the interrupt flag, never throws, and the caller gets "an interrupt was seen" back to restore it at the very
 * end. One absolute deadline: an interrupt can only make a pause shorter, never the wait longer. Pure Java (tested).
 */
public final class StillWait {
    private StillWait() {
    }

    public interface Clock {
        long nanoTime();
    }

    public interface Pauser {
        /** pause about this long; true = an interrupt was seen (and cleared) */
        boolean pause(long nanos);
    }

    public static final Clock SYSTEM = System::nanoTime;

    /**
     * parks until the time is up without throwing; clears the interrupt flag (an interrupt also leaves an unpark
     * permit behind, so one park can return at once - it parks again until the time is really up)
     */
    public static final Pauser PARK = nanos -> {
        long end = System.nanoTime() + nanos;
        boolean seen = Thread.interrupted();
        while (true) {
            long left = end - System.nanoTime();
            if (left <= 0) {
                return seen;
            }
            LockSupport.parkNanos(left);
            seen |= Thread.interrupted();
        }
    };

    public static final class Result {
        /** the speed stayed below the threshold for stillS before the deadline */
        public boolean still;
        /** an interrupt arrived (flag cleared): restore it when everything is done */
        public boolean interrupted;
    }

    /**
     * Until |speed| < threshold for {@code stillS} in a row - the window starts at the first valid still reading and
     * restarts on motion or an invalid (NaN) reading - at most {@code maxS} from the first call of the clock; a reading
     * taken after that deadline is rejected (never "still" after the deadline).
     * {@code refresh} (e.g. the bulk-cache clear) runs before every reading; a RuntimeException from it or from the
     * speed reading ends the wait (not still).
     */
    public static Result waitStill(Clock clock, Pauser pauser, Runnable refresh, DoubleSupplier speed,
                                   double threshold, double stillS, double maxS) {
        Result r = new Result();
        r.interrupted = Thread.interrupted();
        long start = clock.nanoTime(), deadline = start + (long) (maxS * 1e9), stillNs = (long) (stillS * 1e9);
        long stillSince = Long.MIN_VALUE;                   // none yet: the window starts at the first still reading
        try {
            while (true) {
                refresh.run();
                double v = speed.getAsDouble();
                long now = clock.nanoTime();
                if (now > deadline) {
                    break;                                  // a reading after the deadline never counts
                }
                if (!Double.isFinite(v) || !(Math.abs(v) < threshold)) {
                    stillSince = Long.MIN_VALUE;            // moving or no valid reading: start over
                } else if (stillSince == Long.MIN_VALUE) {
                    stillSince = now;
                }
                if (stillSince != Long.MIN_VALUE && now - stillSince >= stillNs) {
                    r.still = true;
                    break;
                }
                long left = deadline - now;
                if (left <= 0) {
                    break;
                }
                r.interrupted |= pauser.pause(Math.min(10_000_000L, left));
            }
        } catch (RuntimeException e) {
            r.still = false;
        }
        r.interrupted |= Thread.interrupted();
        return r;
    }

    /**
     * {@link #waitStill}, then {@code block} ONLY if the stillness was confirmed before the deadline AND
     * {@code writesBlocked} says the hub still accepts the write; otherwise nothing is commanded (the blocker stays
     * where it is). A RuntimeException from {@code block} is swallowed (best effort at shutdown).
     */
    public static Result blockWhenStill(Clock clock, Pauser pauser, Runnable refresh, DoubleSupplier speed,
                                        double threshold, double stillS, double maxS,
                                        java.util.function.BooleanSupplier writesBlocked, Runnable block) {
        Result r = waitStill(clock, pauser, refresh, speed, threshold, stillS, maxS);
        if (r.still && !writesBlocked.getAsBoolean()) {
            try {
                block.run();
            } catch (RuntimeException ignored) {
                // best effort
            }
        }
        return r;
    }
}
