package org.firstinspires.ftc.teamcode.lr1.hw;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/** review 10 Dec: a motor's bulk-read validity comes from ITS hub only (found by connection info) */
public class HubMatchTest {
    private static final String[] HUBS = {"USB (embedded); module 173", "USB (embedded); module 2"};

    @Test
    public void theMotorsOwnHubIsFound() {
        assertEquals(0, LR1Hardware.matchHub("USB (embedded); module 173", HUBS));
        assertEquals(1, LR1Hardware.matchHub("USB (embedded); module 2", HUBS));
    }

    @Test
    public void noneOrAmbiguousIsUnknown() {
        assertEquals(-1, LR1Hardware.matchHub("USB (embedded); module 9", HUBS));
        assertEquals(-1, LR1Hardware.matchHub(null, HUBS));
        assertEquals(-1, LR1Hardware.matchHub("x", new String[]{"x", "x"}));
    }
}
