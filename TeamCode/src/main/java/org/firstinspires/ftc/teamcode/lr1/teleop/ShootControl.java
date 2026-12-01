package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.BlockerSequence;
import org.firstinspires.ftc.teamcode.lr1.logic.G407Counter;

/**
 * Hold-to-shoot on top of the v12.1 {@link BlockerSequence} (same use as LR1 AUTO). Pure Java (unit tested).
 * <ul>
 *   <li>Trigger PRESSED (rising edge) with the interlocks OK, at least one ball counted and the sequence BLOCKED:
 *       request a volley (back-off, RETRACT, dwell 0.71 s, then feed). 0 held: nothing (an empty robot would only
 *       end in "BLOCKER?" - fix the count with the D-pad);</li>
 *   <li>feeding (kicker + indexer) only while {@code shooterReady} (flywheel, with the sequence's dip grace) AND
 *       {@code aimOk} (turret aimed + every shot gate, NO grace: a loss stops the feed in the same loop);</li>
 *   <li>trigger RELEASED, interlock lost or a fault: cancel = kicker and indexer stop at once, the blocker stays
 *       RETRACTED until both are still for 0.30 s, then BLOCK;</li>
 *   <li>a flywheel dip while the kicker runs = one ball out ({@link G407Counter#onShot()});</li>
 *   <li>the indexer pushes a ball toward the turret only inside the LOAD RANGE (else it holds);</li>
 *   <li>a finished volley needs a new press (the trigger stays held: nothing happens until it is pressed again).</li>
 * </ul>
 * Outputs must be applied kicker + indexer FIRST, blocker LAST (the caller does that).
 */
public class ShootControl {
    public final BlockerSequence seq = new BlockerSequence();
    private final TeleOpConfig cfg;
    private boolean lastTrigger = false, faultEvent = false;
    private double lastRpm = 0, backOffStart = Double.NaN;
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
        if (pressed && interlockOk && g407.held() > 0 && seq.state() == BlockerSequence.State.BLOCKED) {
            seq.request();
        }
        if (!trigger || !interlockOk) {
            seq.cancel();
        }
        double dipLevel = targetRpm * (1 - LR1Config.SHOOTER_DIP_FRAC);
        double r = Double.isFinite(rpm) ? rpm : 0;
        dip = seq.kicker() && targetRpm > 0 && r < dipLevel && lastRpm >= dipLevel;
        lastRpm = r;
        if (dip) {
            g407.onShot();
        }
        boolean idxOk = Double.isFinite(idxTicks);
        boolean backOffDone = !Double.isNaN(backOffStart) && idxOk
                && backOffStart - idxTicks >= LR1Config.INDEXER_BACKOFF_TICKS;
        boolean indexerStill = !idxOk || !Double.isFinite(idxVel) || Math.abs(idxVel) < 20;
        int ballsLeft = trigger ? Math.max(1, g407.held()) : 0;
        seq.update(t, shooterReady, aimOk && interlockOk, dip, backOffDone, kickerPower == 0, indexerStill,
                ballsLeft);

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
