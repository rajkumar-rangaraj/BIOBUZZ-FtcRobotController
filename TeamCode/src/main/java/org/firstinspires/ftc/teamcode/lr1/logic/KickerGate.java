package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * Review round 1 (11 Dec): bench OpModes may run the kicker only while the drop gate is commanded OPEN (unlocked) and
 * has had {@link ManualFeed#OPEN_DELAY_S} to travel out - a kicker running against the LOCKED gate pushes the stack
 * onto the lock (it broke LR83 once). Pure Java.
 */
public final class KickerGate {
    public static final String HINT = "kicker held: open the gate (Y) to run the kicker";

    private KickerGate() {
    }

    /**
     * @param wanted        the kicker power asked for
     * @param gateOpenSince when the gate was last commanded OPEN (NaN = commanded LOCKED / unknown)
     * @return the power allowed now (0 while the gate is locked or still opening)
     */
    public static double power(double t, double wanted, double gateOpenSince) {
        boolean open = !Double.isNaN(gateOpenSince) && t - gateOpenSince >= ManualFeed.OPEN_DELAY_S - 1e-9;
        return open && Double.isFinite(wanted) ? wanted : 0;
    }
}
