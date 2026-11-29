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
            assertFalse("from " + s, AutoFlow.mayDrive(step, true));
        }
        assertTrue(AutoFlow.mayDrive(Step.PARK, true));
        assertFalse(AutoFlow.mayDrive(Step.PARK, false));
        assertFalse(AutoFlow.mayDrive(Step.SHOOT, true));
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
