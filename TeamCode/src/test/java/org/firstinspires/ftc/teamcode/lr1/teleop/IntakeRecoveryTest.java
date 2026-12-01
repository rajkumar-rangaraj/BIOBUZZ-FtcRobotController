package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.junit.Test;

/** review 2 #3: an empty robot whose count is stuck too high recovers through IntakeControl's own pack checks */
public class IntakeRecoveryTest {
    /** runs the intake with an EMPTY indexer that turns at speedFrac x its free speed; returns the final control */
    private static IntakeControl run(double speedFrac, double seconds, double maxRunS) {
        TeleOpConfig cfg = new TeleOpConfig();
        cfg.packMaxRunS = maxRunS;
        IntakeControl ic = new IntakeControl(cfg);
        ic.setHeld(2);
        ic.g407.onGrip(0.0, 1);                            // a pack check is pending, rollers stopped
        double t = 0.02, ticks = 0, vel = 0, sent = 0;
        for (; t < seconds; t += 0.02) {
            ic.update(t, true, false, true, true, ticks, vel, Double.NaN, sent, 0.5, 1000);
            sent = ic.indexerPower();
            vel = sent * LR1Config.freeTicksPerS(LR1Config.INDEXER) * speedFrac;
            ticks += vel * 0.02;
        }
        return ic;
    }

    @Test
    public void twoFreeFullTravelEmptyRunsLowerAStuckCount() {
        IntakeControl ic = run(1.0, 8.0, 2.5);
        assertEquals(0, ic.g407.held());
        assertTrue("the rollers pull in again", ic.rollerPower() > 0);
    }

    @Test
    public void aSlowOrDraggingIndexerNeverLowersTheCount() {
        // something drags: the run is long enough to cover the whole path, but not at the free speed
        IntakeControl ic = run(0.6, 14.0, 4.0);
        assertEquals(2, ic.g407.held());
        assertEquals(0.0, Math.max(0, ic.rollerPower()), 0);
    }
}
