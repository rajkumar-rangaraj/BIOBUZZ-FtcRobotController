package org.firstinspires.ftc.teamcode.biobuzz.pp;

/**
 * G417: no ball goes at a CELL marked DOWN. Set when the camera fallback sees only DOWN CELLs, or the pose aim's target
 * is marked DOWN (CellMap needs a second sighting to switch targets). It stays set, across mode changes and after the
 * DOWN CELL leaves the view (AimGate's NO_CELL), until an UP CELL is acquired: the camera sees a CELL confirmed UP, or
 * the pose aim's target is known UP. No FTC SDK dependency: unit-tested (ShotSpotTest).
 */
public class DownVeto {
    private boolean on = false;

    /**
     * @param downNow    camera fallback: only CELLs marked DOWN in view; pose aim: its target is marked DOWN
     * @param upAcquired an UP CELL is acquired (see the class comment)
     * @return true: hold every ball
     */
    public boolean update(boolean downNow, boolean upAcquired) {
        if (downNow) {
            on = true;
        } else if (upAcquired) {
            on = false;
        }
        return on;
    }
}
