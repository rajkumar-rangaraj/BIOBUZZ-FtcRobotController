# LR1 Pedro Pathing set-up (students)

LR1 uses **Pedro Pathing 3** - the same version as the BIOBUZZ robot (`TeamCode/build.gradle`:
`com.pedropathing:revhub:3.0.2`, `com.pedropathing:tuning:1.0.3`, maven `https://repo.dairy.foundation/releases/`).
All LR1 numbers live in `lr1/pedro/LR1PedroConstants.java`. Tuning is done with **AutoTune** in a browser:
connect the laptop to the robot Wi-Fi, open **http://192.168.43.1:10158**, choose the procedures named **LR1 ...**.

Before you start: battery >= 12.5 V, a clear area of at least 3 x 3 tiles, `LR1 Auto Check` all PASS for the drive and
the Pinpoint.

## 1. Motor directions - "LR1 1 Mecanum Tuner"

Enter `fl`, `fr`, `bl`, `br`. Each wheel spins; say if it rolled the robot forward. Paste the generated directions into
`drivetrainConfig` **and** into `LR1Hardware` (the component tests use the same directions). Check: `LR1 Component Test`
-> "Drive all directions" PASS.

## 2. Localization - Pinpoint

Measure on the robot (CAD v13 values already in `LR1Config`):

| Value | Meaning (goBILDA convention) | LR1 |
|---|---|---|
| `PINPOINT_X_POD_OFFSET_MM` | how far **left** of the tracking centre the X (forward-rolling) pod is; left = + | **+57.1 mm** (tuner 5 Dec; CAD +30) |
| `PINPOINT_Y_POD_OFFSET_MM` | how far **forward** of the tracking centre the Y (strafe) pod is; forward = + | **-14.7 mm** (tuner 5 Dec; CAD -174) |
| pod type | | `goBILDA_4_BAR_POD` |

1. Run **LR1 Pinpoint Test** (group LR1 Test): push forward -> X must go **up**, push left -> Y must go **up**. If not,
   flip `PINPOINT_X_DIR` / `PINPOINT_Y_DIR` in `LR1Hardware` (Pedro reads the same constants). TUNE.
2. Guided checks in the same OpMode: FORWARD 1 m, LEFT 1 m, ROTATE 360 must PASS. ROTATE: turn the robot about its
   centre (over a tape cross) back onto the tape line. It fails on an end drift > 50 mm **and** on the position
   wandering more than 120 mm from the start **during** the turn (WARN above 75 mm - repeat, turning more carefully
   about the centre): wrong offsets make the reported centre run round a
   circle that closes again after exactly 360 deg, so the end drift alone can look perfect with wrong offsets. Watch
   "max away" on the screen while you turn. A FAIL = offsets wrong: re-measure them, or run **LR1 2 Pinpoint Tuner**
   (enter `pinpoint`, 4-bar pods) and copy its offsets.
   **Units:** the tuner (and the old BIOBUZZ constants: `offsetUnits INCH`, -1.29 / -7.27) gives **inches**; LR1
   keeps the offsets in **mm** (`LR1Config.PINPOINT_*_OFFSET_MM`, `offsetUnits = MM` in `LR1PedroConstants`).
   Multiply inch values by 25.4 before pasting (e.g. -7.27 in = -184.7 mm) - never paste inch numbers into the
   `_MM` fields, and do not change `offsetUnits` on its own (`LR1Hardware.configurePinpoint` also uses mm).
3. **LR1 Pedro Localization Test** (group LR1 Pedro Tuning): drive 1 tile forward -> x +24 in, 1 tile left -> y +24 in,
   turn left -> heading up.

## 3. Velocities, braking, PIDFs - "LR1 3 Foresight Tuner"

It drives the robot by itself (forward / strafe max velocity, natural deceleration, braking, heading and translational
controllers). Paste the whole generated `foresightConfig` over the START values in `LR1PedroConstants` (they are the
BIOBUZZ numbers, marked TUNE) and set `FORESIGHT_TUNED = true`. The robot mass (`ROBOT_MASS_KG`, 15.3 kg CAD estimate -
weigh it) is not a Pedro 3 setting: Foresight measures the deceleration instead. Re-run step 3 if the mass changes by
more than ~1 kg or the wheels / motors change.

## 4. Check - "LR1 4 Tests" and LR1 Pedro Line Test

AutoTune Tests: localization, line, curve, hold. Then **LR1 Pedro Line Test**: 48 in forward / back; the end error
should be < 1 in and < 2 deg. While `FORESIGHT_TUNED = false` the Line Test does not move unless you confirm in INIT
(hold LB + RB, press Y) - stand by with B. Only then run the LR1 AUTO (it never drives while `FORESIGHT_TUNED = false`).

Then **LR1 Pedro Strafe Test** (needs 3 ft clear LEFT and in FRONT, ~1 min): Pedro at 0.30 drives LEFT 24 in, back,
FORWARD 24 in, back. Each leg shows time, distance, average / peak speed and OK / SLOW / STALLED (log
`strafetest_*.csv`, per-loop `strafetrace_*.csv`). Pedro's target at 0.30 is 18 in/s sideways, 23 in/s forward.
PASS = every leg OK: done within 8 s and peak >= half the target (sideways >= 9 in/s, forward >= 11.6 in/s; a 24 in
leg in about 2-3 s). The INIT default is what the Field Tour + AUTOs use (hub speed control, no boost) and should
PASS. **X** = RAW power instead: reproduces the 6 Dec problem (sideways SLOW / STALLED). **Y** = sideways boost on
(a sideways leg gets at least `MIN_SIDEWAYS_POWER` = 0.40 Pedro power, `LegSpeed`; off by default,
`LR1PedroConstants.SIDEWAYS_BOOST`).

**Drive motor mode.** Pedro never sets a motor run mode and the SDK keeps the last OpMode's mode; the LR1 TeleOps
switch the drive to the hub's speed control (RUN_USING_ENCODER). The 5 Dec Foresight values were measured that way
(forward speed per unit power at 0.4 = 77.3 in/s = the full-power top speed: linear, as speed control gives). Since
7 Dec `LR1PedroConstants.drivetrain()` sets `DRIVE_RUN_MODE` = **RUN_USING_ENCODER** every time - tuners, tests,
AUTOs and the Field Tour - and the tour + AUTOs set it again after INIT, after `LR1Hardware` (which puts the drive on
raw power). On raw power Pedro's sideways power at 0.30 (0.23) cannot beat LR1's strafe friction. If you ever
change `DRIVE_RUN_MODE`, re-run step 3.
## Where the values go

| What | File / field |
|---|---|
| motor names / directions | `LR1PedroConstants.drivetrainConfig` + `LR1Hardware` |
| pod offsets | `LR1Config.PINPOINT_X/Y_POD_OFFSET_MM` (**mm** - convert tuner inches x 25.4) |
| pod directions | `LR1Hardware.PINPOINT_X_DIR / _Y_DIR` |
| everything from the Foresight Tuner | `LR1PedroConstants.foresightConfig`, then `FORESIGHT_TUNED = true` |
| AUTO start / park poses, CELL aim point | `lr1/auto/LR1AutoBase` (TODO: BIOBUZZ placeholders) |
