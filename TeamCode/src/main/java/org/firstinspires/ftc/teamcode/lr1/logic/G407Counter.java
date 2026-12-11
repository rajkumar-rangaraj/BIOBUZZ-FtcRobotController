package org.firstinspires.ftc.teamcode.lr1.logic;

/**
 * G407 sensorless ball count (SOFTWARE_PLAN "G407 v11" + the v12.1 mitigations). Events come from the motors:
 * count IN = indexer current step ({@link CurrentStepDetector}), grip = roller current step, count OUT = flywheel dip,
 * pack check = stall position of the stack. This class keeps {@code held} (0..4, never more) and decides the rollers:
 * <ul>
 *   <li>held 0-1 BURST: rollers SWEEP (0.8); held 2-3 SINGLE: rollers LOAD (0.4); held 4 FULL: rollers -1.0 at once
 *       for 0.5 s, then stop (the braked shaft-0 nip holds ball 5 out);</li>
 *   <li>BURST: held + grips in the last 0.3 s >= 4: rollers -1.0 at once (0.3 s); SINGLE: a SECOND grip in 0.3 s
 *       (one ball at a time; one grip at held 3 is the legal 4th ball); FULL: any grip;</li>
 *   <li>after EVERY count edge: reverse pulse -0.4 for 0.25 s (pushes a 2nd ball out of R1's grip); an edge while 4
 *       are already held = a 5th ball: -1.0 reject;</li>
 *   <li>grip with no count edge for 0.6 s: rollers -1.0 (0.3 s) and ask for a pack check;</li>
 *   <li>pack reading 5: eject (rollers -1.0, indexer -0.3 for 0.3 s); a pack reading != the edge count = disagree
 *       (rumble); while picking held = the LARGER of the two;</li>
 *   <li>rollers IN only while held < 4 AND the pack check of the LAST grip / count edge agrees (every new event makes
 *       the old agreement stale until its own pack check).</li>
 * </ul>
 * OWNER CONTRACT (future TeleOp / AUTO intake): every grip / count edge sets {@link #packCheckWanted()}; the owner
 * must run the pack check AT ONCE whenever it is true (indexer LOADING until the stack stalls on the kicker, ~0.7 s,
 * then {@link #onPackReading}). The rollers pause only for that check - a check that is never run would stop the
 * intake for good, so the intake loop must treat packCheckWanted() as its next action, not an option. A reading
 * that does not confirm the count asks for another check by itself.
 * Pure Java (unit tested).
 */
public class G407Counter {
    public enum Mode { BURST, SINGLE, FULL }

    public static final int MAX_HELD = 4;
    public double sweepPower = 0.8, loadPower = 0.4;
    public double pulsePower = -0.4, pulseS = 0.25;
    public double rejectPower = -1.0, rejectS = 0.3, fullReverseS = 0.5;
    public double gripWindowS = 0.3, gripNoEdgeS = 0.6;
    public double ejectIndexerPower = -0.3, ejectS = 0.3;

    private int held = 0;
    private int edges = 0, shots = 0;
    /** a first LOW confirmed-stall reading waiting for its recheck (-1 = none) */
    private int lowCandidate = -1;
    private double reverseUntil = -1, reversePower = 0;
    private double ejectUntil = -1;
    private final double[] grips = new double[8];
    private int gripN = 0;
    private double lastGripT = Double.NaN, lastEdgeT = -1e9;
    private boolean packAgrees = true, packCheckWanted = false, fullEvent = false, disagreeEvent = false;

    public int held() {
        return held;
    }

    public Mode mode() {
        return held >= MAX_HELD ? Mode.FULL : held >= 2 ? Mode.SINGLE : Mode.BURST;
    }

    /** a count edge (ball entering the shaft-0 nip); no rollers IN again until a pack check agrees with it */
    public void onCountEdge(double t) {
        edges++;
        lastEdgeT = t;
        lastGripT = Double.NaN;
        lowCandidate = -1;
        int before = held;
        held = Math.min(MAX_HELD, held + 1);
        packCheckWanted = true;
        packAgrees = false;
        if (before >= MAX_HELD) {
            reverse(t, rejectPower, rejectS);              // an edge with 4 held = a 5th ball at the nip: reject
            disagreeEvent = true;
        } else if (held >= MAX_HELD) {
            reverse(t, rejectPower, fullReverseS);
            fullEvent = true;
        } else {
            reverse(t, pulsePower, pulseS);
        }
    }

    /** a grip (roller current step); {@code balls} = 2 for the bigger "two side by side" step */
    public void onGrip(double t, int balls) {
        for (int i = 0; i < Math.max(1, balls); i++) {
            grips[gripN % grips.length] = t;
            gripN++;
        }
        lastGripT = t;
        lowCandidate = -1;
        packCheckWanted = true;
        packAgrees = false;
        if (gripWouldOverfill(t)) {
            reverse(t, rejectPower, rejectS);
        }
    }

    /**
     * SOFTWARE_PLAN G407 rules 1 + 2: BURST (held 0-1): held + grips in the last 0.3 s reaches 4; SINGLE (held 2-3):
     * a SECOND grip in 0.3 s (take ONE ball at a time - one grip at held 3 is the legal 4th ball); FULL: any grip.
     */
    private boolean gripWouldOverfill(double t) {
        int g = gripsSince(t - gripWindowS);
        switch (mode()) {
            case BURST: return held + g >= MAX_HELD;
            case SINGLE: return g >= 2;
            default: return true;
        }
    }

    /**
     * the stack's stall position says {@code n} balls are touching (n may be 5 = a ball pressed into the nip). A reading
     * that leaves the count unconfirmed (eject, or fewer than held) asks for another pack check, so the rollers can
     * never stay locked out with no check pending. Never lowers {@code held} (see the 3-argument form).
     */
    public void onPackReading(double t, int n) {
        onPackReading(t, n, false);
    }

    /**
     * @param confirmedStall the reading comes from a real stall of the stack (not a "free running = empty" guess). Only
     *                       such a reading may LOWER held, and only when the NEXT stall check gives the same lower
     *                       number (review 1 Dec: stop the rollers + recheck first) - balls do leave uncounted (a
     *                       missed dip), and a count stuck too high would block the intake forever.
     */
    public void onPackReading(double t, int n, boolean confirmedStall) {
        packCheckWanted = false;
        if (n > MAX_HELD) {
            lowCandidate = -1;
            ejectUntil = t + ejectS;
            reverse(t, rejectPower, ejectS);
            packAgrees = false;
            packCheckWanted = true;
            disagreeEvent = true;
            held = MAX_HELD;
            return;
        }
        if (confirmedStall && n >= 0 && n < held) {
            if (lowCandidate == n) {
                lowCandidate = -1;                         // the recheck says the same: believe the stack
                held = n;
                packAgrees = true;
                return;
            }
            lowCandidate = n;                              // first low stall reading: rollers stay off, recheck
            packAgrees = false;
            packCheckWanted = true;
            disagreeEvent = true;
            return;
        }
        lowCandidate = -1;
        packAgrees = n == held;
        if (!packAgrees) {
            disagreeEvent = true;
        }
        int before = held;
        held = Math.max(held, Math.max(0, n));
        if (held >= MAX_HELD && before < MAX_HELD) {
            reverse(t, rejectPower, fullReverseS);
            fullEvent = true;
        }
        if (held == n) {
            packAgrees = true;
        }
        packCheckWanted = !packAgrees;
    }

    /** a flywheel dip while the kicker runs = one ball out (does not prove the pack: a pending check stays pending) */
    public void onShot() {
        shots++;
        held = Math.max(0, held - 1);
        lowCandidate = -1;
    }

    /** driver button "held = N"; a pending pack check stays pending (the rollers do not come back IN by this) */
    public void setHeld(int n) {
        held = Math.max(0, Math.min(MAX_HELD, n));
        packAgrees = !packCheckWanted;
        lowCandidate = -1;
    }

    /**
     * @param t           time (s)
     * @param wantIntake  driver / AUTO wants to pick up
     * @return roller power (+ = ball IN)
     */
    public double rollerPower(double t, boolean wantIntake) {
        if (!Double.isNaN(lastGripT) && t - lastGripT >= gripNoEdgeS && lastGripT > lastEdgeT) {
            lastGripT = Double.NaN;
            packCheckWanted = true;
            reverse(t, rejectPower, rejectS);
        }
        if (t < reverseUntil) {
            return reversePower;
        }
        if (!wantIntake || held >= MAX_HELD || !packAgrees) {
            return 0;
        }
        return mode() == Mode.BURST ? sweepPower : loadPower;
    }

    /** NaN = the counter does not override the indexer; else the eject power */
    public double indexerOverride(double t) {
        return t < ejectUntil ? ejectIndexerPower : Double.NaN;
    }

    private int gripsSince(double since) {
        int n = 0;
        for (int i = 0; i < Math.min(gripN, grips.length); i++) {
            if (grips[i] >= since) {
                n++;
            }
        }
        return n;
    }

    private void reverse(double t, double power, double seconds) {
        if (t < reverseUntil) {                             // already reversing: the stronger and the longer win
            reversePower = Math.min(reversePower, power);
            reverseUntil = Math.max(reverseUntil, t + seconds);
        } else {
            reversePower = power;
            reverseUntil = t + seconds;
        }
    }

    public boolean packAgrees() {
        return packAgrees;
    }

    public boolean packCheckWanted() {
        return packCheckWanted;
    }

    /** true once when held reached 4 (rumble) */
    public boolean takeFullEvent() {
        boolean e = fullEvent;
        fullEvent = false;
        return e;
    }

    /** true once when the pack reading and the edge count disagreed (rumble) */
    public boolean takeDisagreeEvent() {
        boolean e = disagreeEvent;
        disagreeEvent = false;
        return e;
    }

    public int edges() {
        return edges;
    }

    public int shots() {
        return shots;
    }

    public void reset(int startHeld) {
        held = Math.max(0, Math.min(MAX_HELD, startHeld));
        edges = 0;
        shots = 0;
        reverseUntil = -1;
        ejectUntil = -1;
        gripN = 0;
        lastGripT = Double.NaN;
        lastEdgeT = -1e9;
        packAgrees = true;
        packCheckWanted = false;
        fullEvent = false;
        disagreeEvent = false;
        lowCandidate = -1;
    }
}
