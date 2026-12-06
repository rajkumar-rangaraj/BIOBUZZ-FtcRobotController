package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * One deadline for the end of an OpMode (the SDK's stuck-in-stop monitor gives stop() 900 ms before it restarts the
 * robot app). Optional steps (waits, settle reads) only get what is left after the mandatory cleanup's reserve; a
 * close that may block (VisionPortal) runs on a helper thread that is waited for a bounded time only. Pure Java.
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

    /**
     * Runs {@code r} on a daemon thread and waits at most {@code maxS} for it (a close that hangs never holds the
     * caller). The wait itself is not cut short by an interrupt of the caller (the flag is kept).
     *
     * @return true = it finished in time (also when it threw)
     */
    public static boolean runBounded(Runnable r, double maxS, String name) {
        Thread th = new Thread(() -> {
            try {
                r.run();
            } catch (RuntimeException ignored) {
                // a failing close must not take the stop with it
            }
        }, name);
        th.setDaemon(true);
        th.start();
        long end = System.nanoTime() + (long) (Math.max(0, maxS) * 1e9);
        boolean interrupted = false;
        while (th.isAlive()) {
            long left = end - System.nanoTime();
            if (left <= 0) {
                break;
            }
            try {
                th.join(Math.max(1, left / 1_000_000L));
            } catch (InterruptedException e) {
                interrupted = true;
            }
        }
        if (interrupted) {
            Thread.currentThread().interrupt();
        }
        return !th.isAlive();
    }
}
