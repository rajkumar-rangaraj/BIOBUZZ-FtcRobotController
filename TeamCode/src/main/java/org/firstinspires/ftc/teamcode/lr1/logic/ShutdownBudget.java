package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * One deadline for the end of an OpMode (the SDK's stuck-in-stop monitor gives stop() 900 ms before it restarts the
 * robot app). Closes that may block (VisionPortal, the log file) run on helper threads started first and are waited
 * for only until the ONE deadline; optional steps (waits, settle reads) only get what is left of it. Synchronous hub
 * I/O of the caller is NOT bounded by this (best effort). Pure Java.
 */
public final class ShutdownBudget {
    private final StillWait.Clock clock;
    private final long startNs;
    private final double totalS, reserveS;

    /**
     * @param totalS   the whole shutdown, well under 900 ms
     * @param reserveS kept back for the mandatory cleanup at the end (log / localizer close)
     */
    public ShutdownBudget(StillWait.Clock clock, double totalS, double reserveS) {
        this.clock = clock;
        this.startNs = clock.nanoTime();
        this.totalS = totalS;
        this.reserveS = reserveS;
    }

    public double elapsedS() {
        return (clock.nanoTime() - startNs) / 1e9;
    }

    /** time left in the whole budget (s, >= 0) */
    public double remainingS() {
        return Math.max(0, totalS - elapsedS());
    }

    /**
     * Time for an optional step: min(wanted, remaining - reserve), or 0 when that is less than {@code minS} (not worth
     * starting - skip the step).
     */
    public double grant(double wantS, double minS) {
        double g = Math.min(wantS, remainingS() - reserveS);
        return g >= minS ? g : 0;
    }

    /** starts {@code r} on a daemon helper thread (a RuntimeException in it is swallowed); null r = null thread */
    public static Thread startDaemon(Runnable r, String name) {
        if (r == null) {
            return null;
        }
        Thread th = new Thread(() -> {
            try {
                r.run();
            } catch (RuntimeException ignored) {
                // a failing close must not take the stop with it
            }
        }, name);
        th.setDaemon(true);
        th.start();
        return th;
    }

    /**
     * Waits for the threads until THIS budget's deadline (no extra time per thread; an interrupt of the caller does
     * not cut it short - the flag is kept).
     *
     * @return true = all finished (null threads count as finished)
     */
    public boolean awaitAll(Thread... threads) {
        boolean interrupted = false;
        for (Thread th : threads) {
            while (th != null && th.isAlive()) {
                long leftMs = (long) (remainingS() * 1000);
                if (leftMs <= 0) {
                    break;
                }
                try {
                    th.join(leftMs);
                } catch (InterruptedException e) {
                    interrupted = true;
                }
            }
        }
        if (interrupted) {
            Thread.currentThread().interrupt();
        }
        for (Thread th : threads) {
            if (th != null && th.isAlive()) {
                return false;
            }
        }
        return true;
    }

    /** {@code r} on a helper thread, waited for at most {@code maxS} from now */
    public static boolean runBounded(Runnable r, double maxS, String name) {
        Thread th = startDaemon(r, name);
        return new ShutdownBudget(StillWait.SYSTEM, maxS, 0).awaitAll(th);
    }
}
