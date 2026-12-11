package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * SOFTWARE_PLAN "Motor protection (v10.1)": the REV hubs do NOT limit current, so the indexer / rollers protect
 * themselves every loop. Taper above 3.5 A (linear to 50 % power at 4.0 A); cutoff at >= 4.0 A for 0.3 s, or a stall
 * (|power| >= 0.3 and |velocity| < 20 ticks/s for 0.3 s) -> power 0 for 0.5 s, retry once, then JAM (latched until
 * {@link #reset()}). The retry counter clears after 3 s of normal running. Pure Java (unit tested).
 */
public class MotorGuard {
    public enum State { OK, TAPER, OFF_RETRY, JAM }

    public double taperA = 3.5, cutoffA = 4.0, cutoffS = 0.3;
    public double stallPower = 0.3, stallTicksPerS = 20, stallS = 0.3;
    public double offS = 0.5, clearS = 3.0;
    public int retries = 1;

    private State state = State.OK;
    private double overSince = Double.NaN, stallSince = Double.NaN, offUntil = 0, okSince = 0;
    private int trips = 0, totalTrips = 0;
    private String lastReason = "";

    /**
     * @param t     time (s)
     * @param cmd   requested power
     * @param amps  measured current (A; NaN = not read this loop: only the stall rule then)
     * @param vel   encoder velocity (ticks/s)
     * @return power to send to the motor
     */
    public double update(double t, double cmd, double amps, double vel) {
        if (state == State.JAM) {
            return 0;
        }
        if (state == State.OFF_RETRY) {
            if (t < offUntil) {
                return 0;
            }
            state = State.OK;
            okSince = t;
            overSince = Double.NaN;
            stallSince = Double.NaN;
        }
        // review 11 Dec: an unread loop (NaN) keeps the over-current timer (callers that read every Nth loop never
        // tripped); a zero command resets it FIRST (a high sample on that loop is the previous output's), else only a
        // fresh reading below the cut-off resets it
        boolean over = cmd != 0 && !Double.isNaN(amps) && amps >= cutoffA;
        if (cmd == 0 || (!over && !Double.isNaN(amps))) {
            overSince = Double.NaN;
        } else if (over) {
            overSince = Double.isNaN(overSince) ? t : overSince;
        }
        boolean stalled = Math.abs(cmd) >= stallPower && Math.abs(vel) < stallTicksPerS;
        stallSince = stalled ? (Double.isNaN(stallSince) ? t : stallSince) : Double.NaN;

        String reason = null;
        if (!Double.isNaN(overSince) && t - overSince >= cutoffS) {
            reason = String.format("over %.1f A for %.1f s", cutoffA, cutoffS);
        } else if (!Double.isNaN(stallSince) && t - stallSince >= stallS) {
            reason = "stall";
        }
        if (reason != null) {
            lastReason = reason;
            trips++;
            totalTrips++;
            overSince = Double.NaN;
            stallSince = Double.NaN;
            if (trips > retries) {
                state = State.JAM;
            } else {
                state = State.OFF_RETRY;
                offUntil = t + offS;
            }
            return 0;
        }
        if (t - okSince >= clearS) {
            trips = 0;
        }
        if (!Double.isNaN(amps) && amps > taperA) {
            state = State.TAPER;
            double scale = 1.0 - 0.5 * Math.min(1.0, (amps - taperA) / (cutoffA - taperA));
            return cmd * scale;
        }
        state = State.OK;
        return cmd;
    }

    public State state() {
        return state;
    }

    public int totalTrips() {
        return totalTrips;
    }

    public String lastReason() {
        return lastReason;
    }

    /**
     * Y / B "clear faults" (review round 5): ends a LATCHED JAM only; a pending OFF_RETRY pause and the trip count
     * stay, so repeated clears can never restart a stalled motor again and again without it ever latching.
     *
     * @return true = a JAM was cleared
     */
    public boolean clearJam() {
        if (state != State.JAM) {
            return false;
        }
        reset();
        return true;
    }

    public void reset() {
        state = State.OK;
        trips = 0;
        overSince = Double.NaN;
        stallSince = Double.NaN;
    }
}
