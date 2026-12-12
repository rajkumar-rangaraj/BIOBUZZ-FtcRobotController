# LR1 localization (branch `lr1-loc`)

`FusedLocalizer implements LR1Localizer`: goBILDA Pinpoint pose, corrected by AprilTag sightings of the HIVE CELLs
from the turret C270. Field = **Pedro field, inches / radians** = FieldMap frame + 72 in (as `LR1AutoBase.pedro()`).

## Use (TeleOp)

```java
LR1Hardware hw = new LR1Hardware(hardwareMap);
Turret turret = new Turret(hw.turret);                       // zeroed on the mark in INIT
FusedLocalizer loc = new FusedLocalizer(hw, turret, alliance, true, false);   // camera on, no live view
// INIT: loc.setAlliance(a); without an AUTO before: loc.resetToStart()  (the Pinpoint keeps the AUTO pose otherwise)
//       or loc.calibrateAtStart() (robot still: IMU recalibration, start pose once READY again - the TeleOp's HOLD A)
// loop: hw.refresh(); loc.update(); ... loc.xIn(), yIn(), headingRad(), vxInPerS(), isHealthy(), status()
// end:  loc.close();
```

Only `FusedLocalizer` calls `pinpoint.update()`. No webcam / camera error / turret not zeroed = Pinpoint only. The
TeleOp wraps it in `FallbackLocalizer` (lr1.teleop): a constructor or run-time exception = `PinpointOnlyLocalizer`.

## How a fix is made

1. Pinpoint (set up by `LR1Hardware`: 4-bar pods, X +30 mm, Y -174 mm) read as Pedro 3.0.2 does:
   `getPosX/Y(INCH)`, `getHeading(RADIANS)`, `getVelX/Y` = field velocity. Every sample -> `PoseHistory`.
2. Tags: SDK 12 `AprilTagGameDatabase.getCurrentGameTagLibrary()` = BIOBUZZ clusters **30-33 RED SCORING,
   34-37 RED AUDIENCE, 38-41 BLUE AUDIENCE, 42-45 BLUE SCORING** (3.25 in, 36h11, on the CELL bottoms). The SDK gives
   ONE cluster detection, pose = centre of the CELL opening. The library has **no field positions** (all 0) and the
   camera turns with the turret, so `setCameraPose` / `robotPose` are not used: `CameraGeometry` does
   sensor -> portrait roll (90 deg CW) -> 25 deg tilt -> turret angle at the frame time -> robot -> field.
3. CELL openings when UP (VERIFY, old-robot AUTO logs): RED (-12.5, -17.0) and (-12.5, +16.5) in the FieldMap frame,
   height 51.4 in; BLUE = point mirror. A sighting is matched to whichever place of its HIVE fits the pose (the
   practice HIVE had the names swapped vs the manual). Position only: heading always from the Pinpoint IMU.
4. Gates (`LocalizationConfig`): Pinpoint healthy, finite, frame <= 0.25 s old, >= 0.1 s after the last write,
   >= 1 tag (decision margin = the weakest single tag of the frame), range 12-72 in, robot <= 45 in/s and <= 90 deg/s
   now AND at the frame's capture time (pose history), turret <= 60 deg/s (unknown = reject), camera yaw <= 90 deg/s, CELL
   height 51.4 +- 4.5 in (DOWN CELLs out), other place >= 8 in worse.
5. Residual <= 12 in: blend 0.35 (2+ tags) / 0.15 (1 tag), step <= 3 in. Further: outlier; 4 CONSECUTIVE outliers
   (no rejected sighting between them, each a NEWER frame, each <= 0.5 s after the previous) that agree within 4 in ->
   snap (clears a Pinpoint XY JUMP only, never a heading jump). Accepted -> `setPosX/setPosY` (heading untouched).
6. Health: Pinpoint READY, no NaN pose or VELOCITY (NaN velocity is not 'standing still'), pose inside the field
   (+- 2 in), no raw XY jump > 90 in/s x dt + 4 in (latched until reset / snap) and no heading jump (latched until a
   reset). A vision exception at run time closes the camera: Pinpoint only. `close()` in finally, never throws.

`StartPoses`: RED (59.3, 9.49, +90 deg), BLUE (84.7, 134.51, -90 deg) = CELL-wall start (13 Dec: REAR bumper on the
audience wall, intake toward the HIVE), tracking centre 7.99 in off the wall (CAD) - the ONE start-pose source (AUTO, TeleOp, `resetToStart`). VERIFY with a tape measure.
`PoseSession`: the TeleOp trusts the pose only after the start mark was confirmed (INIT A / L3 + R3) or a healthy AUTO end.

## On the robot (LR1 Localization + AprilTag Test, group LR1 Test)

- [ ] Turret on the mark, X; robot on the start mark, Y: pose = start pose.
- [ ] CELL straight ahead (turret 0 = the mark, 13 Dec): bearing ~0 (lens 4.35 in left of the shot line: a few deg), height ~51 in, residual < 2 in. Wrong side -> `CAM_ROLL_DEG = -90`.
- [ ] Turret -30 / -15 / +15 / +30 at the same spot (CELL still in view): the tag pose must not move (> 2 in = `TURRET_SIGN`, lens offset).
- [ ] Camera fps and loop ms with / without the camera; exposure readable under the venue lights.
- [ ] Velocity frame: no tag in view, push sideways at a fixed heading (twice, headings 90 deg apart): "Pinpoint vel"
      says FIELD frame OK (getVelX/Y = d(pos)/dt, `locvel_*.csv`) - else `vxInPerS` must be rotated by the heading.
- [ ] Tape-measure the CELL places + start pose; push 1 m with fixes on: no saw-tooth in the CSV.
