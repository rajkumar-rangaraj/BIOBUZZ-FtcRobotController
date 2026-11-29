package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.lr1.logic.AutoFlow.Step;
import org.junit.Test;

public class AutoFlowTest {

    /** a localization loss in SPIN_UP, SHOOT or PARK always ends in LOCALIZATION_FAULT - never PARK / driving */
    @Test
    public void localizationLossInEveryActiveStepGoesToTheFault() {
        for (Step s : new Step[]{Step.SPIN_UP, Step.SHOOT, Step.PARK}) {
            AutoFlow.LocalizationWatch w = new AutoFlow.LocalizationWatch();
            Step step = s;
            for (double t = 0; t < 1.0; t += 0.02) {
                String health = t < 0.5 ? null : "NO SHOOTING: Pinpoint missing or not READY - pose unknown";
                step = AutoFlow.onLocalization(step, w.update(t, health));
                if (t < 0.5) {
                    assertEquals(s, step);
                }
            }
            assertEquals("from " + s, Step.LOCALIZATION_FAULT, step);
            assertFalse("from " + s, AutoFlow.mayDrive(step, true, true));
        }
        assertTrue(AutoFlow.mayDrive(Step.PARK, true, true));
        assertFalse(AutoFlow.mayDrive(Step.PARK, false, true));
        assertFalse(AutoFlow.mayDrive(Step.SHOOT, true, true));
    }

    /** first unhealthy loop: nothing latched yet, but the robot must neither change step nor start / keep driving */
    @Test
    public void firstUnhealthyLoopHoldsStillWithoutLatching() {
        AutoFlow.LocalizationWatch w = new AutoFlow.LocalizationWatch();
        String health = "NO SHOOTING: Pinpoint missing or not READY - pose unknown";
        for (Step s : new Step[]{Step.SPIN_UP, Step.SHOOT, Step.PARK}) {
            String latched = w.update(0.0, health);
            assertNull(latched);
            assertEquals(s, AutoFlow.onLocalization(s, latched));                  // no fault yet ...
            assertTrue(AutoFlow.waitForLocalization(health, latched));             // ... but wait in place
            assertFalse(AutoFlow.mayDrive(Step.PARK, true, health == null));      // no follow(), drive 0
        }
        assertFalse(AutoFlow.waitForLocalization(null, null));                    // healthy: carry on
        assertFalse(AutoFlow.waitForLocalization(health, health));                // latched: the fault handles it
    }

    @Test
    public void singleBadReadIsDebouncedButALossIsLatched() {
        AutoFlow.LocalizationWatch w = new AutoFlow.LocalizationWatch();
        assertNull(w.update(0.00, "bad"));
        assertNull(w.update(0.04, null));                       // one glitch: forgotten
        assertNull(w.update(0.10, "bad"));
        assertNull(w.update(0.18, "bad"));
        assertEquals("bad", w.update(0.21, "bad"));             // 0.11 s bad: latched
        assertEquals("bad", w.update(0.30, null));              // healthy again: stays latched
        assertEquals(Step.LOCALIZATION_FAULT, AutoFlow.onLocalization(Step.PARK, "bad"));
        assertEquals(Step.DONE, AutoFlow.onLocalization(Step.DONE, "bad"));
        assertEquals(Step.SHOOT, AutoFlow.onLocalization(Step.SHOOT, null));
    }

    @Test
    public void missingFollowerIsUnhealthy() {
        assertTrue(ShootInterlock.localizationHealth(false, true, true).contains("follower"));
        assertNull(ShootInterlock.localizationHealth(true, true, true));
    }
}
