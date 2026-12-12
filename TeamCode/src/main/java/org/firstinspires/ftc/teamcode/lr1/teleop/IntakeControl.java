package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.CurrentStepDetector;
import org.firstinspires.ftc.teamcode.lr1.logic.G407Counter;

/**
 * The TeleOp intake: owner of the {@link G407Counter} (4-ball limit) and of the indexer while not shooting. Pure Java
 * (unit tested).
 *
 * <b>Indexer "load runs"</b> (= the G407 pack check): the indexer runs at LOAD power until the stack stalls on the
 * stopped kicker (|vel| < {@link TeleOpConfig#packStallTicksPerS} for {@link TeleOpConfig#packStallS}, well inside
 * MotorGuard's 0.3 s stall rule), then stops and rests {@link TeleOpConfig#packRestS}. A run starts whenever
 * {@link G407Counter#packCheckWanted()} (OWNER CONTRACT: at once, before anything else of the intake) or while the
 * driver intakes with the rollers IN (so the next ball can enter the shaft-0 nip). Runs need the turret inside the
 * LOAD RANGE (the caller passes it; TeleOpLogic clamps the aim into the range while a run is wanted) and the
 * indexer free (not shooting, no eject); otherwise the run waits (rollers stay stopped while a check is pending).
 *
 * <b>Pack reading</b> at the stall (all distances VERIFY, TEST_PLAN G407-S2): with a count edge during the run, the
 * travel from the edge to the stall says which ball it was: {@code k = 1 + round((nipToKicker - travel) / pitch)}
 * (1..5, 5 = a ball pressed into the nip with 4 held). Without an edge: travel < half a pitch = the count is
 * confirmed; more = uncounted ball(s) came in: the larger of held + 1 and the ball number the travel gives. A run
 * that never stalls and travelled past the whole path without an edge = empty (0). With 0 held nothing can stall:
 * {@link TeleOpConfig#packEmptyS} of free running with no edge answers "0 for now" so the rollers go on (G407's
 * 0.6 s grip-without-edge reject would fire first otherwise); the run continues and corrects upward at its stall.
 * A "count edge" with a speed drop above {@link TeleOpConfig#edgeMaxDipFrac} is the stall itself and is ignored.
 * <b>Count edge</b> = indexer current step + speed dip while LOADING ({@link CurrentStepDetector}); <b>grip</b> =
 * roller current step while the rollers pull IN.
 */
public class IntakeControl {
    public enum Run { IDLE, RUNNING, REST }

    public final G407Counter g407 = new G407Counter();
    public final CurrentStepDetector edgeDetector = new CurrentStepDetector();
    public final CurrentStepDetector gripDetector = new CurrentStepDetector();
    private final TeleOpConfig cfg;

    private Run run = Run.IDLE;
    private double runT = 0, restUntil = -1, stallSince = Double.NaN, startTicks = Double.NaN, edgeTicks = Double.NaN;
    private int lastReading = -1;
    private double lastGripT = -1e9, twoBallWatchUntil = -1, lastUpdateT = Double.NaN;
    private boolean twoBallCounted = false;
    private boolean earlyDone = false;
    private String status = "idle";

    // outputs
    private double rollerPower = 0, indexerPower = 0;

    public IntakeControl(TeleOpConfig cfg) {
        this.cfg = cfg;
        edgeDetector.thresholdA = cfg.edgeThresholdA;
        gripDetector.thresholdA = cfg.gripThresholdA;
    }

    /**
     * @param t              time (s)
     * @param wantIntake     driver holds INTAKE
     * @param wantEject      driver holds EJECT (rollers out, overrides the counter)
     * @param indexerFree    not shooting (blocker closed) and no fault: the intake may use the indexer / rollers
     * @param inLoadRange    turret zeroed and inside the LOAD RANGE (TurretMath.inLoadRange)
     * @param idxTicks       indexer encoder (NaN = missing)
     * @param idxVel         indexer velocity (ticks/s)
     * @param idxAmps        indexer current (NaN = not read)
     * @param idxSent        the power really sent to the indexer last loop (after MotorGuard)
     * @param rollerAmps     roller current (NaN = not read)
     * @param rollerVel      roller velocity (ticks/s)
     */
    public void update(double t, boolean wantIntake, boolean wantEject, boolean indexerFree, boolean inLoadRange,
                       double idxTicks, double idxVel, double idxAmps, double idxSent, double rollerAmps,
                       double rollerVel) {
        boolean idxOk = Double.isFinite(idxTicks) && Double.isFinite(idxVel);
        status = g407.held() >= G407Counter.MAX_HELD ? "FULL (4 held)" : wantIntake ? "intake" : "idle";
        // grip events only while the rollers pull IN; the step keeps growing for one detector window after the edge:
        // if it reaches gripTwoBallA it was two balls side by side = a second grip (G407 rejects it at held 2-3)
        boolean watching = t <= twoBallWatchUntil;
        if ((rollerPower > 0 || watching) && Double.isFinite(rollerAmps)) {
            boolean edge = gripDetector.update(t, rollerAmps, rollerVel);
            if (edge && rollerPower > 0) {
                g407.onGrip(t, 1);
                lastGripT = t;
                twoBallWatchUntil = t + 2 * gripDetector.windowS;
                twoBallCounted = false;
            } else if (watching && !twoBallCounted && Double.isFinite(gripDetector.step())
                    && gripDetector.step() >= cfg.gripTwoBallA) {
                twoBallCounted = true;
                g407.onGrip(t, 1);
                lastGripT = t;
            }
        }
        lastUpdateT = t;
        if (!indexerFree) {
            abortRun(t, false);
            rollerPower = 0;
            indexerPower = 0;
            status = "shooting: intake off";
            return;
        }
        double eject = g407.indexerOverride(t);
        if (!Double.isNaN(eject)) {
            abortRun(t, false);
            indexerPower = eject;
            rollerPower = g407.rollerPower(t, false);
            status = "EJECT 5th ball";
            return;
        }
        if (wantEject) {
            abortRun(t, false);
            indexerPower = 0;
            rollerPower = cfg.ejectRollerPower;
            status = "eject (LB)";
            return;
        }
        double rollers = g407.rollerPower(t, wantIntake);
        boolean wanted = g407.packCheckWanted() || (wantIntake && rollers > 0 && g407.held() < G407Counter.MAX_HELD);
        switch (run) {
            case REST:
                if (t >= restUntil) {
                    run = Run.IDLE;
                }
                indexerPower = 0;
                break;
            case IDLE:
                indexerPower = 0;
                break;
            default:
                break;
        }
        if (run == Run.IDLE && wanted) {
            if (!idxOk) {
                status = "indexer missing: no pack check";
            } else if (!inLoadRange) {
                status = "pack check waits: turret outside LOAD RANGE";
            } else {
                run = Run.RUNNING;
                runT = t;
                startTicks = idxTicks;
                edgeTicks = Double.NaN;
                stallSince = Double.NaN;
                earlyDone = false;
                edgeDetector.reset();
            }
        }
        if (run == Run.RUNNING) {
            updateRun(t, inLoadRange, idxOk, idxTicks, idxVel, idxAmps, idxSent);
        }
        // rollers: the counter decides (stopped while a pack check is pending / at 4 / reversing); never pull IN
        // while the indexer cannot take the ball (turret outside the LOAD RANGE / indexer missing) - review 1 Dec
        rollerPower = g407.rollerPower(t, wantIntake);
        if (rollerPower > 0 && (!inLoadRange || !idxOk)) {
            rollerPower = 0;
            status = !idxOk ? "indexer missing: no intake" : "intake waits: turret outside the LOAD RANGE";
        }
        if (run != Run.RUNNING && g407.packCheckWanted() && !status.startsWith("pack")) {
            status = "pack check pending";
        }
    }

    /** a roller grip was seen recently (the scoop must not move) */
    public boolean gripActive(double t) {
        return t - lastGripT < cfg.gripActiveS;
    }

    private void updateRun(double t, boolean inLoadRange, boolean idxOk, double ticks, double vel, double amps,
                           double sent) {
        double age = t - runT;
        if (!idxOk || !inLoadRange) {
            abortRun(t, true);
            status = "pack check paused: turret left the LOAD RANGE";
            return;
        }
        if (age >= cfg.packMinRunS && indexerPower > 0 && Math.abs(sent) < 1e-9) {
            abortRun(t, true);                              // MotorGuard cut the power: not a real stall
            status = "pack check aborted: indexer protection";
            return;
        }
        indexerPower = cfg.indexerLoadPower;
        status = "loading (pack check)";
        // a real ball entering the nip dips the speed by a few %; the stack stalling (speed ~0) is NOT a count edge
        if (Double.isFinite(amps) && edgeDetector.update(t, amps, vel)
                && edgeDetector.lastDip() < cfg.edgeMaxDipFrac && Math.abs(vel) >= cfg.packStallTicksPerS) {
            edgeTicks = ticks;
            g407.onCountEdge(t);
        }
        boolean still = Math.abs(vel) < cfg.packStallTicksPerS;
        // held 0: nothing can stall. Free running with no edge for packEmptyS = "0 for now" (the rollers may go on);
        // the run continues, so an uncounted ball still gives its stall reading later (the larger count wins)
        if (!earlyDone && g407.held() == 0 && g407.packCheckWanted() && Double.isNaN(edgeTicks)
                && age >= cfg.packEmptyS && !still) {
            earlyDone = true;
            lastReading = 0;
            g407.onPackReading(t, 0);
        }
        if (age >= cfg.packMinRunS && still) {
            if (Double.isNaN(stallSince)) {
                stallSince = t;
            } else if (t - stallSince >= cfg.packStallS) {
                finish(t, reading(ticks, true), true);
                return;
            }
        } else {
            stallSince = Double.NaN;
        }
        if (age >= cfg.packMaxRunS) {
            int n = reading(ticks, false);
            if (n >= 0) {
                // review 2 #3: an EMPTY reading from a run that moved the whole path FREELY (average speed near the
                // LOAD free speed, no edge, no stall) is a confirmed reading: two in a row may lower a count that is
                // stuck too high (G407Counter needs the recheck), so an empty robot can intake again
                double freeTps = cfg.indexerLoadPower * LR1Config.freeTicksPerS(LR1Config.INDEXER);
                boolean free = age > 0 && (ticks - startTicks) / age >= cfg.emptyFreeFrac * freeTps;
                finish(t, n, n == 0 && free);
            } else {
                abortRun(t, true);
                status = "pack check: no stall - retrying";
            }
        }
    }

    /** -1 = no reading */
    int reading(double ticks, boolean stalled) {
        double pitch = cfg.ballPitchMm * cfg.indexerTicksPerMm;
        if (!stalled) {
            // free running past the whole path with no ball seen: the indexer is empty
            boolean empty = Double.isNaN(edgeTicks) && ticks - startTicks >= (cfg.nipToKickerPitches + 1) * pitch;
            return empty ? 0 : -1;
        }
        if (!Double.isNaN(edgeTicks)) {
            return ballFromTravel(ticks - edgeTicks, pitch);
        }
        // no edge seen (e.g. a ball waiting at the nip entered with the start-up transient): a stack that moved
        // half a pitch or more took at least one uncounted ball; its travel says which one (the larger wins)
        double travel = ticks - startTicks;
        int held = g407.held();
        if (travel < pitch / 2) {
            return held;
        }
        return Math.min(G407Counter.MAX_HELD + 1, Math.max(held + 1, ballFromTravel(travel, pitch)));
    }

    /** the k-th ball (1..5) rests nipToKicker - (k - 1) pitches above the nip */
    private int ballFromTravel(double travel, double pitch) {
        long k = 1 + Math.round((cfg.nipToKickerPitches * pitch - travel) / pitch);
        return (int) Math.max(1, Math.min(G407Counter.MAX_HELD + 1, k));
    }

    private void finish(double t, int n, boolean stalled) {
        lastReading = n;
        g407.onPackReading(t, n, stalled);       // only a real stall may lower held (after a recheck)
        indexerPower = 0;
        run = Run.REST;
        restUntil = t + cfg.packRestS;
        status = "pack reading " + n + (g407.packAgrees() ? " (agrees)" : " (DISAGREES)");
    }

    private void abortRun(double t, boolean rest) {
        if (run == Run.RUNNING) {
            run = rest ? Run.REST : Run.IDLE;
            restUntil = t + cfg.packRestS;
        }
        indexerPower = 0;
        stallSince = Double.NaN;
    }

    /** driver "held = N" (D-pad) */
    public void setHeld(int n) {
        g407.setHeld(n);
    }

    public double rollerPower() {
        return rollerPower;
    }

    /** indexer power while not shooting (0 while the shoot sequence owns the indexer) */
    public double indexerPower() {
        return indexerPower;
    }

    /** the caller reads the indexer current only while a run is going (count edges) - one hub command */
    public boolean wantsIndexerAmps() {
        return run == Run.RUNNING;
    }

    /** the caller reads the roller current only while the rollers pull IN (grips) */
    public boolean wantsRollerAmps() {
        return rollerPower > 0 || twoBallWatchUntil >= lastUpdateT;
    }

    /** a pack check is wanted / running: the turret should stay inside the LOAD RANGE */
    public boolean wantsLoadRange(boolean wantIntake) {
        return g407.packCheckWanted() || run == Run.RUNNING || (wantIntake && g407.held() < G407Counter.MAX_HELD);
    }

    public Run run() {
        return run;
    }

    public int lastReading() {
        return lastReading;
    }

    public String status() {
        return status;
    }
}
