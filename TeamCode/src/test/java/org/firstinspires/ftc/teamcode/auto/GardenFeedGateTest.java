package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class GardenFeedGateTest {

    private static final long MS = 1_000_000L, FRAME = 9_000_000_000L;

    /** Review 12 Dec, round 2: a pose loss found by this loop's hold step stops the feed before the next pocket. */
    @Test
    public void poseLostInThisLoopStopsBeforeTheNextPocket() {
        assertTrue(GardenFeedGate.stopReason(true, true, FRAME, FRAME + 2000 * MS).contains("pose"));
        assertTrue(GardenFeedGate.stopReason(true, false, FRAME, FRAME + 50 * MS).contains("pose"));
        assertNull("mid-volley, pose fine: go on (the frame age only gates the first pocket)",
                GardenFeedGate.stopReason(false, true, FRAME, FRAME + 2000 * MS));
    }

    @Test
    public void firstPocketNeedsARecentUpFrame() {
        assertNull(GardenFeedGate.stopReason(false, false, FRAME, FRAME + 120 * MS));
        assertNotNull("stalled camera: frame 0.4 s old", GardenFeedGate.stopReason(false, false, FRAME, FRAME + 400 * MS));
        assertNotNull("no verified frame", GardenFeedGate.stopReason(false, false, 0, FRAME));
    }
}
