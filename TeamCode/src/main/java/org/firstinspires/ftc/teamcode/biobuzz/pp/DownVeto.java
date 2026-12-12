package org.firstinspires.ftc.teamcode.biobuzz.pp;

/**
 * Camera fallback (no pose aim): once only a CELL marked DOWN was in view, no ball goes (G417) until an UP CELL is
 * acquired: the camera sees a CELL confirmed UP, or the pose aim is back with its target CELL known UP. A DOWN CELL
 * dropping out of view (AimGate's NO_CELL) doesn't clear it. No FTC SDK dependency: unit-tested (ShotSpotTest).
 */
public class DownVeto {
    private boolean on = false;

    /**
     * @param cameraAim  the camera fallback aims this loop
     * @param downOnly   only CELLs marked DOWN are in view
     * @param upAcquired an UP CELL is acquired (see the class comment)
     * @return true: hold every ball
     */
    public boolean update(boolean cameraAim, boolean downOnly, boolean upAcquired) {
        if (upAcquired) {
            on = false;
        } else if (cameraAim && downOnly) {
            on = true;
        }
        return on && cameraAim;
    }
}
