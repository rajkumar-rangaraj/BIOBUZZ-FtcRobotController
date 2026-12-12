package org.firstinspires.ftc.teamcode.auto;

/**
 * GARDEN volley: may the feed take its next step (start or continue a pocket)? Asked every loop right after the hold
 * step (which can find a pose loss) and right before ShotFeeder.update. No FTC SDK dependency: GardenFeedGateTest.
 */
public final class GardenFeedGate {
    private GardenFeedGate() {
    }

    /**
     * Null = go on; otherwise why the GARDEN feed stops now (POLLEN kept).
     * @param poseLost           the pose was lost (possibly in this very loop's hold step): never another pocket
     * @param firstPocketStarted the windmill already started the first pocket
     * @param frameNanos         capture time of the frame that re-verified the CELL in front UP
     * @param nowNanos           System.nanoTime() now
     */
    public static String stopReason(boolean poseLost, boolean firstPocketStarted, long frameNanos, long nowNanos) {
        if (poseLost) {
            return "pose lost";
        }
        if (!firstPocketStarted && !CellCheck.stillRecent(frameNanos, nowNanos)) {
            return String.format("the UP frame was %.2f s old before the first pocket", (nowNanos - frameNanos) / 1e9);
        }
        return null;
    }
}
