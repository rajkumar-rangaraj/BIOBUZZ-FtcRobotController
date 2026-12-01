package org.firstinspires.ftc.teamcode.lr1.localization;

/** One CELL cluster sighting from the turret camera, SDK-free (FTC SDK ftcPose, inches). */
public final class Sighting {
    /** SDK cluster name, e.g. "RED AUDIENCE" */
    public final String name;
    public final boolean red;
    /** visible tags of the cluster (1 .. 4) */
    public final int tags;
    /** decision margin (single tags only; NaN for cluster detections, which have none) */
    public final double decisionMargin;
    /** SDK ftcPose x (image right), y (lens axis), z (image up), inches */
    public final double sx, sy, sz;
    /** when the frame was taken (s, System.nanoTime clock) */
    public final double frameT;

    public Sighting(String name, boolean red, int tags, double decisionMargin, double sx, double sy, double sz,
                    double frameT) {
        this.name = name;
        this.red = red;
        this.tags = tags;
        this.decisionMargin = decisionMargin;
        this.sx = sx;
        this.sy = sy;
        this.sz = sz;
        this.frameT = frameT;
    }

    /** RED / BLUE from the SDK 12 BIOBUZZ cluster name, null if it is not a CELL */
    public static Boolean redFromName(String clusterName) {
        if (clusterName == null) {
            return null;
        }
        switch (clusterName) {
            case "RED SCORING": case "RED AUDIENCE": return Boolean.TRUE;
            case "BLUE SCORING": case "BLUE AUDIENCE": return Boolean.FALSE;
            default: return null;
        }
    }
}
