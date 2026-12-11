package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * Backup (manual) TeleOp feed sequence: hold SHOOT -> indexer backs off the stack -> blocker RETRACT -> dwell ->
 * indexer + kicker feed while the flywheel is up to speed. Release -> feed stops at once, the blocker closes once
 * kicker and indexer have been still for {@link #CLOSE_S}. No ball counting, no aim / pose checks. Pure Java.
 */
public class ManualFeed {
    public enum State { IDLE, BACKOFF, OPEN, FEED, CLOSING }

    public static final double BACKOFF_S = 0.15, DWELL_S = 0.40, CLOSE_S = 0.30;

    public double feedPower = 0.5, backoffPower = 0.2, kickerPower = 1.0;

    private State state = State.IDLE;
    private double since = 0;

    /** outputs of the last update */
    public double indexer, kicker;
    public boolean blockerRetract;

    private void go(State s, double t) {
        state = s;
        since = t;
    }

    /**
     * @param shootHeld  driver holds SHOOT
     * @param flywheelOk flywheel on and at speed (feeding pauses while false)
     */
    public void update(double t, boolean shootHeld, boolean flywheelOk) {
        double in = t - since;
        switch (state) {
            case IDLE:
                if (shootHeld) {
                    go(State.BACKOFF, t);
                }
                break;
            case BACKOFF:
                if (!shootHeld) {
                    go(State.IDLE, t);
                } else if (in >= BACKOFF_S) {
                    go(State.OPEN, t);
                }
                break;
            case OPEN:
                if (!shootHeld) {
                    go(State.CLOSING, t);
                } else if (in >= DWELL_S) {
                    go(State.FEED, t);
                }
                break;
            case FEED:
                if (!shootHeld) {
                    go(State.CLOSING, t);
                }
                break;
            case CLOSING:
                if (shootHeld) {
                    go(State.OPEN, t);
                } else if (in >= CLOSE_S) {
                    go(State.IDLE, t);
                }
                break;
        }
        indexer = state == State.BACKOFF ? -backoffPower : state == State.FEED && flywheelOk ? feedPower : 0;
        kicker = state == State.FEED && flywheelOk ? kickerPower : 0;
        blockerRetract = state == State.OPEN || state == State.FEED || state == State.CLOSING;
    }

    /** BACK / fault: everything off, blocker BLOCK at once */
    public void abort(double t) {
        go(State.IDLE, t);
        indexer = 0;
        kicker = 0;
        blockerRetract = false;
    }

    public State state() {
        return state;
    }
}
