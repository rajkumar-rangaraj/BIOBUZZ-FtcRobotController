package org.firstinspires.ftc.teamcode.biobuzz;

/**
 * TeleOp FIRE with the windmill turning continuously at the feed power (BioBuzzConstants.CONTINUOUS_FIRE, coach
 * 12 Dec): no stop on every pocket, no flywheel wait between balls, no pause after a pocket.
 * <ul>
 *   <li>The flywheel must be ready (and the gate ok) once, before the first ball of a burst.</li>
 *   <li>The gate (aim gate) not ok: the windmill stops (PAUSED) and goes on as soon as it is ok again.</li>
 *   <li>No progress for {@code stallSec} while powered: back off for {@code unjamSec} (at most a quarter pocket), then
 *       go on. It never gives up: FIRE released (or B) stops it.</li>
 *   <li>FIRE released: the windmill stops at once, wherever it is (no finishing to the pocket boundary).</li>
 * </ul>
 * Pockets are counted from the encoder on a fixed grid (the first position seen is a boundary): each boundary passed
 * beyond the furthest point reached gives a "SHOT n" event, so short back-offs never count a pocket twice. The
 * driver's unjam (reset()) moves the furthest point back to where the windmill is, so pockets turned back count again.
 * No FTC SDK dependency, so it is unit-tested on the laptop.
 */
public class ContinuousFire implements WindmillFeeder {

    public enum State { IDLE, WAIT_READY, FEEDING, PAUSED, UNJAM }

    static final int STALL_MIN_TICKS = 3;

    private final double pocketTicks;
    private final double feedPower;
    private final double unjamPower;
    private final double unjamSec;
    private final double stallSec;

    private State state = State.IDLE;
    private boolean haveOrigin = false;
    private double origin;
    private int highTicks;
    private boolean rebase = false;
    private int pockets = 0;
    private int jams = 0;
    private int progressTicks;
    private double progressTime;
    private double unjamStart;
    private int unjamStartTicks;
    private double power = 0;
    private String event = null;

    public ContinuousFire(double pocketTicks, double feedPower, double unjamPower, double unjamSec, double stallSec) {
        this.pocketTicks = pocketTicks;
        this.feedPower = feedPower;
        this.unjamPower = unjamPower;
        this.unjamSec = unjamSec;
        this.stallSec = stallSec;
    }

    /** Feed power as saved by "BioBuzz Tune", the rest from constants. */
    public static ContinuousFire fromSettings(TeleOpSettings s) {
        return new ContinuousFire(BioBuzzConstants.INDEXER_TICKS_PER_POCKET, s.feedPower,
                BioBuzzConstants.INDEXER_UNJAM_POWER, BioBuzzConstants.SHOT_UNJAM_SEC,
                BioBuzzConstants.CONTINUOUS_FIRE_STALL_SEC);
    }

    @Override
    public double update(double t, int indexerTicks, boolean flywheelReady, boolean gateOk, boolean wantFire) {
        event = null;
        countPockets(indexerTicks);
        if (!wantFire) {
            if (state != State.IDLE) {
                note(String.format("STOP (fire released) %.2f pockets past the boundary",
                        (indexerTicks - boundaryAtOrBelow(indexerTicks)) / pocketTicks));
            }
            return idle();
        }
        if (state == State.IDLE) {
            state = State.WAIT_READY;
        }
        if (state == State.WAIT_READY) {
            if (!(flywheelReady && gateOk)) {
                power = 0;
                return power;
            }
            note("START (flywheel ready)");
            startMoving(t, indexerTicks);
        }
        if (state == State.UNJAM && gateOk) {
            if (t - unjamStart < unjamSec
                    && unjamStartTicks - indexerTicks < ShotFeeder.UNJAM_MAX_POCKETS * pocketTicks) {
                power = -unjamPower;
                return power;
            }
            startMoving(t, indexerTicks);
        }
        if (!gateOk) {                                          // also ends an automatic back-off (review 12 Dec)
            if (state != State.PAUSED) {
                note("PAUSE (aim gate)");
            }
            state = State.PAUSED;
            power = 0;
            return power;
        }
        if (state == State.PAUSED) {
            note("RESUME (aim gate ok)");
            startMoving(t, indexerTicks);
        }
        if (indexerTicks - progressTicks >= STALL_MIN_TICKS) {
            progressTicks = indexerTicks;
            progressTime = t;
        } else if (t - progressTime >= stallSec) {
            jams++;
            note("JAM " + jams + " (windmill stalled) - backing off");
            state = State.UNJAM;
            unjamStart = t;
            unjamStartTicks = indexerTicks;
            power = -unjamPower;
            return power;
        }
        power = feedPower;
        return power;
    }

    private void startMoving(double t, int indexerTicks) {
        state = State.FEEDING;
        progressTicks = indexerTicks;
        progressTime = t;
    }

    private double idle() {
        state = State.IDLE;
        power = 0;
        return power;
    }

    private void countPockets(int ticks) {
        if (!haveOrigin) {
            haveOrigin = true;
            origin = ticks;
            highTicks = ticks;
        }
        if (rebase) {
            rebase = false;
            highTicks = Math.min(highTicks, ticks);
        }
        if (ticks > highTicks) {
            int passed = (int) (Math.floor((ticks - origin) / pocketTicks) - Math.floor((highTicks - origin) / pocketTicks));
            highTicks = ticks;
            if (passed > 0) {
                pockets += passed;
                note("SHOT " + pockets + " (pocket passed)");
            }
        }
    }

    private double boundaryAtOrBelow(int ticks) {
        return origin + Math.floor((ticks - origin) / pocketTicks) * pocketTicks;
    }

    private void note(String e) {
        event = event == null ? e : event + "; " + e;
    }

    @Override
    public void reset() {
        idle();
        jams = 0;
        rebase = true;
    }

    @Override
    public String event() {
        return event;
    }

    /** Turned (or backing off) for the burst; not while waiting for the first ball or paused by the gate. */
    @Override
    public boolean feeding() {
        return state == State.FEEDING || state == State.UNJAM;
    }

    @Override
    public double targetTicks() {
        return haveOrigin ? boundaryAtOrBelow(highTicks) + pocketTicks : 0;
    }

    @Override
    public int shots() {
        return pockets;
    }

    @Override
    public int jams() {
        return jams;
    }

    @Override
    public boolean jammed() {
        return false;
    }

    @Override
    public String stateName() {
        return state.toString();
    }

    public State state() {
        return state;
    }

    public double power() {
        return power;
    }
}
