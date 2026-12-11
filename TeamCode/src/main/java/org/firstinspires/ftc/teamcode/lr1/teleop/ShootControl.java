package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.BlockerSequence;
import org.firstinspires.ftc.teamcode.lr1.logic.DipDetector;
import org.firstinspires.ftc.teamcode.lr1.logic.G407Counter;
import org.firstinspires.ftc.teamcode.lr1.logic.ReadyGate;

/**
 * Hold-to-shoot on top of the v12.1 {@link BlockerSequence} (same use as LR1 AUTO). Pure Java (unit tested).
 * <ul>
 *   <li>Trigger PRESSED (rising edge) with the interlocks OK, at least one ball counted, the turret inside the LOAD
 *       RANGE (else only ball 1 could go) and the sequence BLOCKED: request a volley (back-off, RETRACT, dwell,
 *       then feed). 0 held: nothing (fix the count with the D-pad);</li>
 *   <li>feeding (kicker + indexer) only while {@code shooterReady} (for the CURRENT target, finite RPM; no grace:
 *       after each ball it waits for the flywheel) AND the dip detector has a settled baseline (a ball fed now is
 *       counted) AND {@code aimOk} (turret aimed + every shot gate);</li>
 *   <li>trigger RELEASED, interlock lost, a fault or {@link #disarm()} (target / pose health changed): cancel =
 *       kicker and indexer stop at once, the blocker stays RETRACTED until both are still for 0.30 s, then BLOCK;
 *       a new volley needs the trigger released and pressed again;</li>
 *   <li>a credible flywheel dip ({@link DipDetector}: 3 % below the best reading of the last 0.1 s, finite readings
 *       only) while the kicker runs = one ball out ({@link G407Counter#onShot()}); held 0 after a dip ends it;</li>
 *   <li>the indexer pushes a ball toward the turret only inside the LOAD RANGE (else it holds).</li>
 * </ul>
 * Outputs must be applied kicker + indexer FIRST, blocker LAST (the caller does that).
 */
public class ShootControl {
    public final BlockerSequence seq = new BlockerSequence();
    private final DipDetector dips = new DipDetector();
    private final TeleOpConfig cfg;
    private boolean lastTrigger = false, faultEvent = false, needRelease = false;
    private double backOffStart = Double.NaN;
    private BlockerSequence.State lastState = BlockerSequence.State.BLOCKED;

    // outputs
    private double kickerPower = 0, indexerPower = 0;
    private boolean retract = false, dip = false;

    public ShootControl(TeleOpConfig cfg) {
        this.cfg = cfg;
    }

    /**
     * @param t             time (s)
     * @param trigger       driver holds SHOOT
     * @param interlockOk   devices present, turret zeroed, no latched fault (ShootInterlock) - false cancels
     * @param shooterReady  flywheel at the target (ReadyGate)
     * @param aimOk         turret aimed (AimGate) AND every shot gate (geometry, speed, localization)
     * @param rpm           measured flywheel RPM
     * @param targetRpm     flywheel target RPM
     * @param idxTicks      indexer encoder (NaN = missing)
     * @param idxVel        indexer velocity (ticks/s)
     * @param inLoadRange   turret inside the LOAD RANGE (the indexer may push toward the turret)
     */
    public void update(double t, boolean trigger, boolean interlockOk, boolean shooterReady, boolean aimOk,
                       double rpm, double targetRpm, double idxTicks, double idxVel, boolean inLoadRange,
                       G407Counter g407) {
        boolean pressed = trigger && !lastTrigger;
        lastTrigger = trigger;
        if (!trigger) {
            needRelease = false;
        }
        if (pressed && !needRelease && interlockOk && g407.held() > 0 && inLoadRange
                && seq.state() == BlockerSequence.State.BLOCKED) {
            seq.request();
        }
        if (!trigger || !interlockOk || needRelease) {
            seq.cancel();
        }
        boolean rpmOk = Double.isFinite(rpm) && targetRpm > 0;
        // a ball out = a credible dip (3 % below the settled best reading of the last 0.1 s) while the kicker ran
        // every sample goes to the detector, an invalid one too (it clears a pending dip confirmation)
        boolean detected = dips.update(t, rpm, kickerPower != 0, targetRpm);
        dip = rpmOk && detected;
        if (dip) {
            g407.onShot();
        }
        // the ready flag is from the shooter's last update: THIS sample must be in the band too (review 2 #4)
        boolean bandNow = ReadyGate.shooterInBand(rpm, targetRpm);
        boolean idxOk = Double.isFinite(idxTicks);
        boolean backOffDone = !Double.isNaN(backOffStart) && idxOk
                && backOffStart - idxTicks >= LR1Config.INDEXER_BACKOFF_TICKS;
        boolean indexerStill = !idxOk || !Double.isFinite(idxVel) || Math.abs(idxVel) < LR1Config.INDEXER_STILL_TPS;
        // the count is honoured: 0 left after a dip ends the volley (no "at least one more")
        int ballsLeft = trigger ? g407.held() : 0;
        // review 4 #6: feeding (re)starts only when the dip detector has a settled baseline - ReadyGate's 60 ms alone
        // could restart the kicker before a ball's dip can be seen (the count would stay high)
        boolean ready = shooterReady && rpmOk && bandNow && dips.baselineValid();
        seq.idxVelForLog = idxVel;
        seq.update(t, ready, aimOk && interlockOk && rpmOk && bandNow, dip, backOffDone,
                kickerPower == 0, indexerStill, ballsLeft);

        kickerPower = seq.kicker() ? LR1Config.KICKER_FEED_POWER : 0;
        switch (seq.indexer()) {
            case BACK_OFF:
                if (Double.isNaN(backOffStart)) {
                    backOffStart = idxTicks;
                }
                indexerPower = -LR1Config.INDEXER_BACKOFF_POWER;
                break;
            case FEED:
                backOffStart = Double.NaN;
                indexerPower = inLoadRange ? cfg.feedIndexerPower : 0;
                break;
            default:
                backOffStart = Double.NaN;
                indexerPower = 0;
                break;
        }
        retract = seq.retract();
        BlockerSequence.State s = seq.state();
        if ((s == BlockerSequence.State.FAULT || s == BlockerSequence.State.FAULT_CLOSING) && s != lastState
                && lastState != BlockerSequence.State.FAULT_CLOSING) {
            faultEvent = true;
        }
        lastState = s;
    }

    /** driver acknowledged a blocker FAULT (only while not holding SHOOT) */
    public void resetFault() {
        if (seq.state() == BlockerSequence.State.FAULT) {
            seq.reset();
        }
    }

    /** the target or the pose health changed: stop this volley; the next needs a fresh trigger press */
    public void disarm() {
        seq.cancel();
        needRelease = true;
    }

    /** the sequence owns the indexer, kicker and blocker (not BLOCKED / FAULT) */
    public boolean active() {
        return !seq.closed();
    }

    public double kickerPower() {
        return kickerPower;
    }

    public double indexerPower() {
        return indexerPower;
    }

    /** true = blocker RETRACT, false = BLOCK */
    public boolean retract() {
        return retract;
    }

    public boolean dip() {
        return dip;
    }

    /** the dip detector can see a ball now (settled 0.1 s baseline) - logged per loop */
    public boolean dipBaselineValid() {
        return dips.baselineValid();
    }

    /** true once when the sequence faulted (rumble) */
    public boolean takeFaultEvent() {
        boolean e = faultEvent;
        faultEvent = false;
        return e;
    }

    public String status() {
        String f = seq.fault();
        return seq.state() + "  shots " + seq.shots() + (f.isEmpty() ? "" : "  " + f);
    }
}
