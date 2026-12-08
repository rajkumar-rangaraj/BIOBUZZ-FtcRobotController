package org.firstinspires.ftc.teamcode.lr1.logic;

import java.util.Locale;

/**
 * Flywheel fault detection for every OpMode that spins the shooter (matches, component test, bench). Latched until
 * {@link #reset()}; the caller sends power 0.
 * <ul>
 *   <li>NO SPEED: |power| above {@link #powerAbove} for {@link #faultS} while the SIGNED measured speed stays under
 *       {@link #minFrac} of the target - belt off, encoder E-SHO unplugged, flywheel blocked, or turning BACKWARDS
 *       (motor leads / direction reversed: -2600 measured for a +2600 target is a fault, not "fast enough");</li>
 *   <li>CURRENT: above {@link #ampsLimit} for {@link #ampsS} (only when the current is read; NaN = not read).</li>
 * </ul>
 * Start-up tolerant: the speed rule ignores the first {@link #startupS}, the current rule the first
 * {@link #ampsStartupS} after a spin-up from 0 (a 6000 RPM motor starts near its ~9 A stall current). Pure Java.
 * <p>
 * 8 Dec (7 Dec logs: 2600 commanded, 0 RPM read, intermittent - a loose turret-harness cable): a NO SPEED fault is
 * {@link #diagnosis() classified} from the motor current read WHILE it was powered in the no-speed window (the caller
 * reads it every loop while {@link #watching()}):
 * <ul>
 *   <li>a reading under {@link #noCurrentA} = no current flows = {@link Diagnosis#POWER_CABLE} (M-SHO / port);</li>
 *   <li>a mean of at least {@link #jamA} that does not fall = stalled = {@link Diagnosis#JAMMED} (ball / belt);</li>
 *   <li>else current flows: the encoder read ~0 ({@link #encoderZeroRpm}) the whole window = the motor turns but the
 *       encoder says nothing = {@link Diagnosis#ENCODER_CABLE} (E-SHO); it reported motion = {@link Diagnosis#LOW_SPEED}
 *       (cause unknown: belt slip / drag);</li>
 *   <li>no reading at all = {@link Diagnosis#UNKNOWN}.</li>
 * </ul>
 * Y re-arms it through {@link #rearm} (review 8 Dec): only a LATCHED fault, at most {@link #maxRearms} per OpMode run
 * (never given back), and EVERY trip (no speed / backwards / overcurrent - whatever its label: the label is only for
 * troubleshooting) only {@link #rearmPauseS} after it - so repeated taps can never keep
 * a stalled flywheel powered. {@link #reset()} = a clean start (a new component-test run).
 */
public class ShooterGuard {
    /** why the flywheel faulted (short label for the "Last button" line and the logs) */
    public enum Diagnosis {
        NONE("none"),
        POWER_CABLE("NO CURRENT = POWER CABLE (M-SHO) / port"),
        ENCODER_CABLE("current normal but 0 RPM = ENCODER CABLE (E-SHO)"),
        JAMMED("HIGH current + 0 RPM = JAMMED (ball / belt)"),
        BACKWARDS("turning BACKWARDS = motor leads / direction"),
        OVERCURRENT("HIGH current while turning = binding / rubbing"),
        LOW_SPEED("current flows, encoder turns but too slow = LOW SPEED (belt slip / drag?)"),
        UNKNOWN("no speed, current not read");

        public final String label;

        Diagnosis(String label) {
            this.label = label;
        }
    }

    public double powerAbove = 0.5, minFrac = 0.10, faultS = 0.5, startupS = 0.5;
    public double ampsLimit = 8.0, ampsS = 1.0, ampsStartupS = 1.5;
    /**
     * Diagnosis thresholds (A, while powered > {@link #powerAbove}): an open circuit reads ~0 A; a free 6000 RPM motor
     * spinning the flywheel up draws a few A (~6.5-8 A falling in the 0.5-1.0 s window); stalled ~9 A (goBILDA stall
     * 9.2 A at 12 V). VERIFY on the bench (LR1BenchShooter: unplug E-SHO / hold the flywheel).
     */
    public double noCurrentA = 0.3, jamA = 7.5, jamNotFallingFrac = 0.9;
    /** Y re-arms of a latched fault per guard (= per OpMode run); each one = a fresh ~1 s full-power attempt */
    public int maxRearms = 3;
    /** any fault re-arms only this long after it tripped (s: the motor cools, the driver looks; review round 2) */
    public double rearmPauseS = 5.0;
    private int rearmsUsed = 0;

    /** |speed| up to this (RPM) = "the encoder reads ~0" (one count per velocity window is ~43 RPM) */
    public double encoderZeroRpm = 50;

    private boolean faulted = false;
    private double lowSince = Double.NaN, ampsSince = Double.NaN, spinUpT = Double.NaN;
    private String reason = "ok";
    private Diagnosis diagnosis = Diagnosis.NONE;
    private int lowN = 0;
    private double lowMaxRpm = 0, faultT = Double.NaN, lastT = Double.NaN;
    private double lowSum = 0, lowMin = Double.NaN, lowFirst = Double.NaN, lowLast = Double.NaN, faultAmps = Double.NaN;

    public double update(double t, double power, double measured, double target) {
        return update(t, power, measured, target, Double.NaN);
    }

    /**
     * @param t          time (s)
     * @param power      power the controller wants to send
     * @param measured   measured speed, SIGNED (same unit as target; NaN = no encoder = 0)
     * @param target     target speed (<= 0 = off)
     * @param amps       motor current (NaN = not read this loop)
     * @return the power that may be sent (0 once faulted)
     */
    public double update(double t, double power, double measured, double target, double amps) {
        lastT = t;
        if (faulted) {
            return 0;
        }
        if (target <= 0) {
            spinUpT = Double.NaN;
            lowSince = Double.NaN;
            ampsSince = Double.NaN;
            clearSamples();
            return power;
        }
        if (Double.isNaN(spinUpT)) {
            spinUpT = t;
        }
        double m = Double.isNaN(measured) ? 0 : measured;
        boolean low = Math.abs(power) > powerAbove && m < minFrac * target && t - spinUpT >= startupS;
        lowSince = low ? (Double.isNaN(lowSince) ? t : lowSince) : Double.NaN;
        if (!low) {
            clearSamples();
        } else {
            lowMaxRpm = Math.max(lowMaxRpm, Math.abs(m));
        }
        if (low && Double.isFinite(amps)) {
            lowN++;
            lowSum += amps;
            lowMin = Double.isNaN(lowMin) ? amps : Math.min(lowMin, amps);
            if (Double.isNaN(lowFirst)) {
                lowFirst = amps;
            }
            lowLast = amps;
        }
        if (!Double.isNaN(lowSince) && t - lowSince >= faultS) {
            if (m < -encoderZeroRpm) {                     // 8 Dec bug bash (BB04 #7): one -43 RPM count is noise
                return fault(Diagnosis.BACKWARDS, String.format(Locale.US, "SHOOTER BACKWARDS: %.0f for a target of "
                        + "%.0f - motor direction / leads?", m, target));
            }
            Diagnosis d = classify();
            double a = d == Diagnosis.POWER_CABLE ? lowMin : lowN > 0 ? lowSum / lowN : Double.NaN;
            faultAmps = a;
            String what = String.format(Locale.US, "SHOOTER NO SPEED: power %.2f for %.1f s, %.0f of %.0f RPM, %s",
                    power, faultS, m, target, Double.isNaN(a) ? "current not read" : String.format(Locale.US,
                            "%.1f A", a));
            String fix = d == Diagnosis.POWER_CABLE ? "reseat the shooter POWER cable M-SHO (CH motor port 3)"
                    : d == Diagnosis.ENCODER_CABLE ? "reseat the shooter ENCODER cable E-SHO (CH encoder port 3)"
                    : d == Diagnosis.JAMMED ? "free the flywheel (ball / belt)"
                    : d == Diagnosis.LOW_SPEED ? "check the belt / flywheel drag"
                    : "check M-SHO / E-SHO / belt / flywheel";
            return fault(d, what + " -> " + d.label + ": " + fix + ", then tap Y");
        }
        if (!Double.isNaN(amps)) {
            boolean high = amps > ampsLimit && t - spinUpT >= ampsStartupS;
            ampsSince = high ? (Double.isNaN(ampsSince) ? t : ampsSince) : Double.NaN;
            if (!Double.isNaN(ampsSince) && t - ampsSince >= ampsS) {
                faultAmps = amps;
                return fault(Diagnosis.OVERCURRENT, String.format(Locale.US, "SHOOTER CURRENT: %.1f A > %.1f A for "
                        + "%.1f s - %s", amps, ampsLimit, ampsS, Diagnosis.OVERCURRENT.label));
            }
        }
        return power;
    }

    /** the no-speed window's currents (read while powered) -> what is wrong */
    private Diagnosis classify() {
        if (lowN == 0) {
            return Diagnosis.UNKNOWN;
        }
        if (lowMin < noCurrentA) {
            return Diagnosis.POWER_CABLE;                   // also one drop-out: a loose contact
        }
        boolean notFalling = lowLast >= jamNotFallingFrac * lowFirst;
        if (lowSum / lowN >= jamA && notFalling) {
            return Diagnosis.JAMMED;
        }
        return lowMaxRpm <= encoderZeroRpm ? Diagnosis.ENCODER_CABLE : Diagnosis.LOW_SPEED;
    }

    private void clearSamples() {
        lowMaxRpm = 0;
        lowN = 0;
        lowSum = 0;
        lowMin = lowFirst = lowLast = Double.NaN;
    }

    private double fault(Diagnosis d, String why) {
        faulted = true;
        faultT = lastT;
        diagnosis = d;
        reason = why;
        return 0;
    }

    /** true = the speed is low under power now: read the current EVERY loop (it decides the diagnosis) */
    public boolean watching() {
        return !faulted && !Double.isNaN(lowSince);
    }

    /** why {@link #rearm} would refuse now (null = it would re-arm, or no fault is latched) */
    public String rearmRefusal(double t) {
        if (!faulted) {
            return null;
        }
        if (rearmsUsed >= maxRearms) {
            return "no re-arms left (" + maxRearms + " used) - fix it, restart the OpMode";
        }
        double wait = rearmPauseS - (t - faultT);
        if (wait > 0) {
            return String.format(Locale.US, "%s - wait %.0f s, then Y", diagnosis.name(), Math.ceil(wait));
        }
        return null;
    }

    /** Y / B: re-arm a LATCHED fault if {@link #rearmRefusal} allows (uses one re-arm); true = re-armed */
    public boolean rearm(double t) {
        if (!faulted || rearmRefusal(t) != null) {
            return false;
        }
        rearmsUsed++;
        reset();
        return true;
    }

    public int rearmsLeft() {
        return maxRearms - rearmsUsed;
    }

    /** when the latched fault tripped (NaN = none) */
    public double faultT() {
        return faultT;
    }

    /** NONE until a fault */
    public Diagnosis diagnosis() {
        return diagnosis;
    }

    /** the current the diagnosis was made from (A; NaN = none / not read) */
    public double faultAmps() {
        return faultAmps;
    }

    public boolean faulted() {
        return faulted;
    }

    public String reason() {
        return reason;
    }

    public void reset() {
        faulted = false;
        lowSince = Double.NaN;
        ampsSince = Double.NaN;
        spinUpT = Double.NaN;
        reason = "ok";
        diagnosis = Diagnosis.NONE;
        faultAmps = Double.NaN;
        faultT = Double.NaN;
        clearSamples();
    }
}
