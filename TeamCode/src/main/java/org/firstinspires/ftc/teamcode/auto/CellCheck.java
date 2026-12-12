package org.firstinspires.ftc.teamcode.auto;

import java.util.List;

/**
 * G417: never launch into a downward CELL. Is our CELL up? From the camera height of the CELL (HiveVision.Target
 * heightIn) over the last frames of the aim. No FTC SDK dependency: laptop-tested in CellCheckTest.
 */
public final class CellCheck {
    private CellCheck() {
    }

    /**
     * Camera heights at the S1 shot spot: UP read 46.1-46.3 in (9 Nov), DOWN 29.3-32.1 in (13 Nov). The threshold sits
     * half-way, ~7 in from both (the old 45 in left only 1 in for an UP CELL: one low reading and AUTO would keep all 4
     * pre-loads). CALIBRATE: every AUTO logs height_in.
     */
    public static final double UP_MIN_HEIGHT_IN = 39.0;
    /** The verdict uses the median of the last this-many frames of our CELL, so one odd frame can't flip it. */
    public static final int FRAMES = 5;
    /**
     * The CELL in front of the shot spot is at most this far (camera floor distance): the CELL in front read 36-39 in
     * (9 and 13 Nov), the far CELL of our HIVE 55-69 in (13-14 Nov). AUTO shoots only at the CELL in front.
     */
    public static final double FRONT_MAX_FLOOR_IN = 47.0;

    /** Is a CELL at this camera floor distance the one in front of the shot spot (NaN: no)? */
    public static boolean front(double floorIn) {
        return floorIn <= FRONT_MAX_FLOOR_IN;
    }

    /** Median of the last {@link #FRAMES} heights (NaN when there are none). */
    public static double median(List<Double> heightsIn) {
        int n = Math.min(FRAMES, heightsIn.size());
        if (n == 0) {
            return Double.NaN;
        }
        double[] h = new double[n];
        for (int i = 0; i < n; i++) {
            h[i] = heightsIn.get(heightsIn.size() - n + i);
        }
        java.util.Arrays.sort(h);
        return n % 2 == 1 ? h[n / 2] : (h[n / 2 - 1] + h[n / 2]) / 2;
    }

    /** True when the CELL is up (a NaN height, i.e. no frames, is not up). */
    public static boolean up(double medianHeightIn) {
        return medianHeightIn >= UP_MIN_HEIGHT_IN;
    }

    /**
     * GARDEN volley (G417, review 12 Dec): right before its feed starts, after the settle and the flywheel wait, at least
     * one NEW frame of the CELL in front (since {@code framesBefore}) and the verdict over all frames UP (so that new
     * latest frame is up too). A CELL that tipped during the settle stops it.
     */
    public static boolean freshUp(List<Double> heightsIn, int framesBefore) {
        return heightsIn.size() > framesBefore && up(heightsIn);
    }

    /** GARDEN volley: the verifying frame may be at most this old (capture time) when the first pocket starts. */
    public static final double FEED_FRAME_MAX_AGE_SEC = 0.3;

    /**
     * GARDEN volley (review 12 Dec, round 2): a detection counts only if its camera frame was CAPTURED after
     * {@code afterNanos} (the settle and the flywheel done), not merely unread (a stalled camera hands out an old frame
     * once). 0 = no capture time: never counts.
     */
    public static boolean capturedAfter(long frameNanos, long afterNanos, long nowNanos) {
        return frameNanos != 0 && frameNanos > afterNanos && frameNanos <= nowNanos;   // a "future" frame: wrong clock
    }

    /** ... and that frame is still at most FEED_FRAME_MAX_AGE_SEC old at {@code nowNanos} (the first pocket's start). */
    public static boolean stillRecent(long frameNanos, long nowNanos) {
        return frameNanos != 0 && nowNanos >= frameNanos && nowNanos - frameNanos <= (long) (FEED_FRAME_MAX_AGE_SEC * 1e9);
    }

    /**
     * Review 12 Dec, round 3: the SDK stamps a webcam frame when its callback takes it from the native buffer, so ONE
     * buffered frame from before the settle can carry a time after it. The first frame stamped after {@code afterNanos}
     * is therefore not used to verify UP (a DOWN reading on it still vetoes, in the op mode); only a SECOND, distinct
     * frame (newer stamp than the first) is.
     */
    public static final class SecondFrame {
        public enum Verdict { IGNORE, FIRST, USE }

        private final long afterNanos;
        private long firstNanos = 0;

        public SecondFrame(long afterNanos) {
            this.afterNanos = afterNanos;
        }

        public Verdict offer(long frameNanos, long nowNanos) {
            if (!capturedAfter(frameNanos, afterNanos, nowNanos)) {
                return Verdict.IGNORE;
            }
            if (firstNanos == 0) {
                firstNanos = frameNanos;
                return Verdict.FIRST;
            }
            return frameNanos > firstNanos ? Verdict.USE : Verdict.IGNORE;   // the same frame again: not a second one
        }
    }

    /**
     * The verdict over an aim's frames (oldest first): UP only when the median of the last {@link #FRAMES} AND the latest
     * frame are both up. A latest frame that reads DOWN vetoes the shot (the CELL may just have tipped): G417 fails safe.
     */
    public static boolean up(List<Double> heightsIn) {
        return !heightsIn.isEmpty() && up(median(heightsIn)) && up(heightsIn.get(heightsIn.size() - 1));
    }
}
