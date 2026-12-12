# LR1 robot code (team 37102 Technically Functional)

Code for the new robot **LR1** (event 5 Dec 2026). Design reference: BioBuzzBot2 `docs/SOFTWARE_PLAN.md`,
`docs/WIRING.md`, `docs/TEST_PLAN.md`, `docs/BENCH_TESTS.md`, `cad/params.py`.

| Package | What is in it |
|---|---|
| `lr1.hw` | `LR1Config` (every config name, port, limit - the ONLY place names are spelled), `LR1Hardware` (the only class that calls `hardwareMap`; missing devices are allowed), `CsvLog` |
| `lr1.logic` | pure Java, unit tested: `TurretMath` / `TurretGuard` (soft limits -90..+90 deg since 13 Dec, speed cap, encoder watchdog), `MotorGuard` (motor protection), `ShooterGuard`, `ShootInterlock`, `ShotTable`, `BlockerSequence`, `G407Counter`, `FlywheelController`, `CheckEvaluators` (PASS/FAIL rules), ... |
| `lr1.subsystems` | `Turret` (limits + guard + manual zero), `Shooter` (software flywheel control + ready gate + guard, 4000 RPM cap), `ProtectedMotor` |
| `lr1.test` | `LR1ComponentTest`, `LR1AutoCheck`, `LR1PinpointTest` and the shared `ComponentCheck` / `Checks` |
| `lr1.bench` | bench OpModes from BENCH_TESTS.md (BL0, BL1, I6, S2, S-cal, servo PWM, wiring system check) |
| `lr1.pedro` | `LR1PedroConstants`, AutoTune procedures `LR1PedroTuning`, Pedro localization / line tests - see [PEDRO_SETUP.md](PEDRO_SETUP.md) |
| `lr1.auto` | `LR1 AUTO RED/BLUE (skeleton)` - **@Disabled for the 13 Dec event** (8 Dec bug bash: unguarded route); `LR1 PARK` / `LEAVE BALLS + PARK` RED/BLUE |
| `lr1.teleop` | `LR1 TeleOp RED/BLUE` (competition TeleOp, below): pure `TeleOpLogic` (+ `ShotSolver`, `DriveMath`, `ShootControl`, `IntakeControl`, `ScoopControl`), `FieldConstants`, `TeleOpConfig`, `LocalizerProvider` / `FallbackLocalizer` / `PinpointOnlyLocalizer` |
| `lr1.localization` | `LR1Localizer` interface (the fused Pinpoint + AprilTag localizer is built on branch lr1-loc) |

## 13 Dec event: START with the INTAKE toward the HIVE, turret HOME = FRONT (coach, 11 Dec)

**Start poses** (`localization/StartPoses`, `auto/ParkPlan`): the SAME tape marks as before, the robot turned 180 deg -
the REAR bumper (launcher side) ON the wall, the INTAKE toward the HIVE. The Pinpoint tracking centre is now
**7.99 in** off the wall (CAD rear -213.5 mm, tracking centre 10.5 mm behind the CAD origin; it was 9.86 in with the
intake on the wall).

| Start | Tape mark | RED pose (field centre frame) | INIT text |
|---|---|---|---|
| CELL WALL (= the AUDIENCE wall) - TeleOp START / HOLD A / pose reset, PARK AUTOs D-pad LEFT | audience wall, straight in front of our up CELL (x -12.7) | (-12.7, -62.51, +90 deg) | `CELL WALL tape mark on the AUDIENCE wall (in front of our up CELL): REAR bumper ON the wall, INTAKE toward the HIVE` |
| ALLIANCE WALL - PARK AUTOs D-pad RIGHT | our alliance wall, midway between the FLOWER and the LOADING ZONE (y 0) | (-62.51, 0, 0 deg) | `ALLIANCE WALL tape mark on our alliance wall, midway between the FLOWER and the LOADING ZONE: REAR bumper ON the wall, INTAKE toward the HIVE` |

BLUE = RED turned 180 deg about the field centre. The RED / BLUE TeleOp shows the CELL-WALL line at INIT ("Start: ...").
MANUAL has no start pose / heading (robot-centric) - nothing changed there except the turret jog limits.

**PARK / LEAVE BALLS AUTOs**: leg 0 drives straight **FORWARD** off the wall (CELL WALL 24 in - the rear then clears a
LEAVE BALLS preload touching the front end of a robot side before it turns; ALLIANCE WALL straight on to the lane, 24.9
in), then to `AutoField.LANE_X` turning to heading 0 (intake toward the field), along the lane, and straight BACK into
the slot (rear 3 in off our alliance wall). No leg turns more than 90 deg (a 180 has no "short way" next to the
partner). Unit tested: swept CAD footprint vs walls / HIVE frame / FLOWERs / a partner in the other slot, preloads,
the 28 s cut after the longest wait (`ParkPlanTest`).

**FLOWER AUTO ("LR1 AUTO COLLECT FLOWER + PARK") is UNCHANGED**: its own starts, park and INIT text
(`FlowerPlan.start` / `park` / `startMark`, intake bumper ON the wall as before). Its turret also stays still on the
mark - which is now the FRONT (see the LOAD RANGE question).

**Turret** (`LR1Config`, `TurretMath`): signed degrees, 0 = shooter straight over the INTAKE, + = CCW (CHECK). The
alignment mark is **0** (INIT HOLD X / START + HOLD Y zero there: turn the turret by hand until the shooter points over
the intake). Range = `TURRET_CENTER_DEG` 0 +- `TURRET_HALF_RANGE_DEG` **90** = **-90..+90** (set the half-range to
180 later - the one constant; every wanted direction is first put in the window [-180, 180), then clamped to the nearer
limit). Slow zones 65..90 and -65..-90 (0.15 power, 90 deg/s), the outward speed cap ramps from 45 deg; guard LIMIT at
+-95; a seek from -60 to +60 goes through 0. Swing bench: D-pad L = -90, R = +90, A = 0. MANUAL jog: -85..+85.
Camera fusion: `CameraGeometry` uses the same angle (0 = shooter forward) through cos / sin only - no change needed
(unit tested at the new start, turret 0).

**!! OPEN QUESTION - turret LOAD RANGE (`LR1Config.TURRET_LOAD_CENTER_DEG` 180 +- 90 = 90..270) !!** It is a PHYSICAL
hand-off limit, not a code rule (BioBuzzBot2 `docs/DESIGN.md` "LOAD RANGE 90..270": near turret 0 the kicker sits on
the backing side and pushes the ball against the last indexer Gecko 32 - both over-squeeze; the hand-off cradle was
only modelled over 90..270; SOFTWARE_PLAN "Turret LOAD RANGE"; REVIEWS 6b). With HOME = FRONT +-90 the turret only
touches it at its limits, so **as shipped the RED / BLUE TeleOp never feeds a ball into the turret: RB does not store
and SHOOT ALL never opens** (INIT shows "!! TURRET LOAD RANGE 90..270 is outside the turret range -90..+90"). MANUAL
has no LOAD RANGE gate (it feeds at any turret angle - at the front now), and the FLOWER AUTO stores with the turret on
the mark (front). Coach: either bench-prove the hand-off at turret 0 / +-45 / +-90 (TEST_PLAN I8 with 70.5 / 71 / 73.5
balls) and then set `TURRET_LOAD_CENTER_DEG = 0` (one line; every TeleOp flow test already runs that way: `FrontLoad`),
or keep the turret home at the rear for loading.

Shot table: ONE data class `lr1.logic.ShotTableData` (distance, RPM, time of flight, max moving-shot speed; may be
regenerated by the simulation - format documented at its top). `LR1Config.SHOT_*`, AUTO and TeleOp all read it.

## OpMode list (11 Dec cleanup, for the 13 Dec event)

The Driver Hub list was too long. Finished troubleshooting OpModes and all old v1 (BIOBUZZ) robot OpModes are hidden
with `@Disabled` (each line says why); no code was deleted (tests and other classes still use it). To bring one back:
remove its `@Disabled` line and build. New OpModes merged later (e.g. the FLOWER-scoop AUTO and "scoop from flowers"
from the other branch) are not affected.

**KEPT (visible):**

| OpMode | Group | Why |
|---|---|---|
| LR1 TeleOp RED / LR1 TeleOp BLUE | LR1 | competition TeleOp |
| LR1 TeleOp MANUAL (backup) | LR1 | backup TeleOp (hold-to-shoot since 11 Dec) |
| LR1 PARK RED / BLUE | LR1 | event AUTO |
| LR1 LEAVE BALLS + PARK RED / BLUE | LR1 | event AUTO |
| LR1 AUTO COLLECT FLOWER + PARK RED / BLUE | LR1 | event AUTO option (merged from auto-scoop 11 Dec; gate LOCKED throughout) |
| LR1 Scoop Flower | LR1 | FLOWER collect TeleOp (merged from auto-scoop 11 Dec; gate LOCKED throughout) |
| LR1 Field Tour (every tile) | LR1 Test | pose / drive check on the field |
| LR1 Shoot Test (web) | LR1 Bench | ShootRig: the shooting reference the team tested 10 Dec |
| LR1 Shot Table Builder (web) | LR1 Bench | same ShootRig; the RED / BLUE shot table is still being tuned |
| LR1 Kicker Test (only kicker) | LR1 Bench | current kicker debugging |
| LR1 Turret Swing 90 (slow) | LR1 Bench | current turret debugging |
| LR1 Scoop Jog / LR1 Blocker Jog (port 5) / LR1 Kicker Jog (dead space) | LR1 Bench | pit adjustments |
| LR1 Roller Calibrate (rollers EMPTY) | LR1 Bench | REQUIRED before matches: RED / BLUE need it to call the stack EMPTY |
| LR1 System Check (wiring) | LR1 Bench | pit wiring check |
| LR1 Component Test / LR1 Auto Check | LR1 Test | pit component checks (one by one / all in a row) |
| LR1 Localization + AprilTag Test | LR1 Test | the TeleOp uses the camera (`LocalizerProvider.USE_CAMERA`); camera / pose debugging |
| LR1 Pedro Line / Localization / Strafe Test | LR1 Pedro Tuning | PARK AUTOs drive with Pedro |

**DISABLED (hidden):**

| OpMode | Why |
|---|---|
| BioBuzz TeleOp, BioBuzz AUTO RED / BLUE, OLD AUTO RED / BLUE, BioBuzz Arm Setup / Calibration / Field Tour / Pinpoint Setup / Shot Log / System Check / Tune / Vision Test / Wiring Check | old v1 (BIOBUZZ) robot, not LR1 |
| Hello World, Motor Test, TEST Indexer + Flywheel, StarterBot Mecanum Chassis Teleop (Mec BioBuzz StarterBot Teleop was already hidden) | old v1 code outside lr1 (groups "Test" / "StarterBot") |
| LR1 AUTO RED / BLUE (skeleton) | already hidden since 8 Dec (unguarded route, shooting AUTO) |
| LR1 BL0 Blocker Back-drive Torque, LR1 BL1 Blocker 200 Cycles | old blocker crank benches, done (v12.1 drop gate now) |
| LR1 Blocker v17 Cal | v17 blocker not fitted (`BLOCKER_V17` false) - re-enable when it is (see the v17 section) |
| LR1 Servo PWM-off Test (per servo) | done: the PWM-after-STOP fix (`forgetLastKnown`) is global |
| LR1 Wheel Friction / Wheel Deep / Wheel Ratio Check, LR1 Straight Line Test | drive diagnosis done |
| LR1 Motor + Drive Test (all motors) | first wiring test done; System Check / Component Test cover it |
| LR1 S-cal Shooter Speed + Scatter, LR1 Flywheel 6000 FULL SPEED | old shooter benches, superseded by the web shoot tests |
| LR1 I6 Indexer Run-in + Speed Step, LR1 S2 Ball Count | old indexer benches, done |
| LR1 Gate Angle Test (web) | gate angle measured (LOCK 85), done |
| LR1 Pinpoint Test | superseded by the Pedro Localization Test / Pinpoint tuner and the Field Tour |

## Driver Station configuration ("LR1")

Configure exactly these names (Driver Station -> Configure Robot). Expansion Hub RS485 address **2**.

| Name | Hub / port | Device type | Notes |
|---|---|---|---|
| `fl` | Control Hub motor 0 | goBILDA 5202/3/4 series motor | 435 RPM, FORWARD (30 Nov robot test) |
| `bl` | Control Hub motor 1 | goBILDA 5202/3/4 series motor | 435 RPM, FORWARD |
| `turret` | Expansion Hub motor 2 | goBILDA 5202/3/4 series motor | 435 RPM, 2.75:1 turret kit, soft limits -90..+90 deg, mark 0 = front (30 Nov: swapped with the indexer) |
| `shooter` | Control Hub motor 3 | goBILDA 5202/3/4 series motor | 6000 RPM, belt 1:1 |
| `fr` | Expansion Hub motor 0 | goBILDA 5202/3/4 series motor | 435 RPM, reversed in code |
| `br` | Expansion Hub motor 1 | goBILDA 5202/3/4 series motor | 435 RPM, reversed in code |
| `indexer` | Control Hub motor 2 | goBILDA 5202/3/4 series motor | 1150 RPM, BRAKE |
| `rollers` | Expansion Hub motor 3 | goBILDA 5202/3/4 series motor | 1150 RPM |
| `kicker` | Control Hub servo **4** (6 Dec, as wired) | **Continuous Rotation Servo** | goBILDA Super Speed servo (3 Dec, was 25-4) - must be programmed to CONTINUOUS mode (Servo Programmer). 10 Dec: re-programmed to CONTINUOUS it turned backwards - `LR1Config.KICKER_REVERSED = true`, applied in `LR1Hardware` for every OpMode (positive power = push the ball into the flywheel). 11 Dec: in every TeleOp the kicker runs ONLY while shooting with the gate open, never while LOCKED. 6 Dec: shares the 4-5 pair (one 2 A fuse) with the blocker - if either drops out while shooting, move the blocker to a free Expansion Hub pair |
| `scoop` | Expansion Hub servo **3** (6 Dec, as wired) | Servo | 25-2; servo port 2 stays EMPTY |
| `blocker` | Control Hub servo **5** (6 Dec, as wired) | Servo | 25-2 drop gate (300° = position 0..1). **Every OpMode (10 Dec): BLOCK / LOCK = servo 85° (85/300 = 0.283; 65 and 70 let balls through with a full stack, 10 Dec), RETRACT / UNLOCK = servo 0° (0.0, axle fully out)** - `LR1Config.BLOCKER_BLOCK_POS` / `BLOCKER_RETRACT_POS`, so BLOCK > RETRACT now (the old crank was 0.30 / 0.75). Measured with "LR1 Gate Angle Test (web)" at http://192.168.43.1:8080/dash: 0° = fully out, 60° = half way in, 157.5° / 225° = fully in |
| `pinpoint` | Control Hub I2C bus 0 | goBILDA Pinpoint Odometry Computer | 2 x 4-bar pods |
| `Webcam 1` | Control Hub USB 2.0 | Webcam | C270 on the turret |

The encoders are on the same port numbers as their motors. No ball sensors (counting is sensorless, G407).
Every test runs with only part of this configured: missing names are listed and skipped.

## Tests (group "LR1 Test")

Logs: `/sdcard/lr1/*.csv` -> `adb pull /sdcard/lr1`.

### LR1 Component Test - one component at a time

1. Battery >= 12.5 V. Robot **on blocks** if you test the drive. No balls in the robot.
2. INIT, PLAY. D-pad up/down chooses a component; the screen shows its config name, planned port, where the config
   really put it, what + should mean, live encoder / velocity / current, and the result.
3. **A** runs it. **B** stops it at once: the running check's motors 0, kicker 0, blocker to BLOCK, a scoop that is
   mid-swing goes PWM OFF (limp where it is - it does not return), then every motor 0 and the blocker to BLOCK
   (`LR1Hardware.stopAll`, which also switches the scoop PWM off unless it is resting at STOW). The same safe stop
   runs when the OpMode ends or crashes.
   * Motors (each wheel, indexer, rollers): + power then - power, 1.2 s each, low power (drive 0.30, indexer 0.30,
     rollers 0.40). PASS = encoder counts, encoder sign = power sign, speed >= 50 % of power x free speed, current
     below the limit. MotorProtection cuts the motor above 4 A (or a stall) -> FAIL.
   * Drive all directions: forward, back, left, right, turn CCW, turn CW; every wheel sign must match the mecanum mix.
     Asks "robot on blocks?" once.
   * Turret: first turn it **by hand onto the alignment mark** and press **X** (zero = 0 deg = shooter over the intake, 13 Dec). Then A swings it
     mark -> +30 -> -30 -> mark at <= 0.15 power (>= 0.10 = `TURRET_MIN_POWER` outside the 2 deg deadband), always
     inside the soft limits. Each leg
     FAILS at once if the turret has not moved 5 deg toward the target after 0.5 s, travels more than the leg + 10 deg,
     or is not settled within 4 deg after 3 s; also on a wrong encoder sign, > 2 A, or a guard fault (encoder
     watchdog: |power| >= 0.10 with < 2 ticks of motion for 0.25 s, + 0.15 s after the power comes on).
   * Shooter: software controller to 2600 RPM; PASS = ready (1.5 % for 60 ms) within 4 s, current at speed < 3 A.
     The shooter guard FAILS it if power > 0.5 for 0.5 s gives < 10 % of the target or a BACKWARDS speed
     (belt / encoder / direction), or if it draws > 8 A for 1 s after the first 1.5 s.
   * Kicker / blocker / scoop have no sensor: after a COMPLETE run press **Y** if you saw it move right (PASS) or
     **RB** if not (FAIL); an aborted run stays SKIP. The scoop only runs while the chord **LB + RB + A** is HELD for
     the whole swing (it swings 170 deg); letting go stops it (PWM off). Its PWM goes off once it has settled on the
     deploy stop; after a complete run it keeps HOLDING STOW (so it cannot drop). The blocker ends at BLOCK.
   * Pinpoint (READY and no drift while still), camera (streams, fps), battery, hubs (2 hubs, input voltages).

### LR1 Auto Check - everything in a row

INIT, PLAY, answer: robot on blocks? (no = drive skipped), turret on the mark? (yes = zero + test). Right before the
scoop it asks for the chord: HOLD LB + RB + A for the whole swing (B = skip). It runs every check, asks "did it move
correctly?" for the servos, and ends with a PASS / WARN / FAIL / SKIP table on the screen and in `autocheck_*.csv`.
B aborts the running check (same safe stop as above). Unplugged devices are SKIP.

### Turret zero (every OpMode)

The turret encoder is **not** reset at INIT any more (review 1 Dec; every other encoder is). A zero made on the
alignment mark (AUTO INIT: turret turned by hand onto the mark, **HOLD X 1 s** with the turret still) is carried to
the next OpMode of the same power cycle (`TurretZeroMemory`) - so the TeleOp after AUTO is zeroed without anybody
touching the robot. The chain breaks (= "not zeroed", the turret does not move) after a power cycle / app restart,
when the encoder no longer reads where it was last seen (> 5 deg: encoder reset, turned while unpowered - the benches
that reset encoders invalidate it), and on a
turret LIMIT, encoder JUMP or ENCODER fault (an ENCODER fault means the turret may have turned without counting, so the
START + HOLD Y re-zero then skips the 20 deg plausibility check - round 2 N1). While a CURRENT / ENCODER fault is
latched the guard still watches for JUMP / LIMIT and upgrades the fault (round 2 N2). AUTO holds the turret still for its last 0.5 s and every OpMode remembers the
settled reading after its stop (the TeleOp INIT screen shows how far the encoder moved since). Not zeroed = no powered turret motion at all in AUTO / TeleOp (System Check: only
with the LB + RB bench chord, +-20 deg). A zero clears the bulk cache at once and the rest of that loop sends the
turret power 0 only (`Turret.zeroOnMark(hw::refresh)`): a stale pre-reset encoder read would otherwise look like a
JUMP in the next loop.

Turret faults in a match (team decision, review 4): B clears a turret CURRENT fault only with a trusted zero, at most
twice per OpMode run (`TurretFaultClear`). ENCODER stays pit-only: the guard trips because the count did not change
while powered, and nothing on LR1 can prove afterwards that the count was kept - there is no absolute turret sensor,
an unplugged / intermittent encoder simply keeps its last count (so the reading looks "continuous"), and a counting
encoder afterwards only proves it works NOW, not where the turret went meanwhile.
### LR1 Pinpoint Test - pushes by hand

X = reset + IMU calibration (robot still). D-pad left/right picks FORWARD 1 m / LEFT 1 m / ROTATE 360; A starts at a
tape mark, push the robot, A finishes. PASS: 1000 +- 30 mm along, < 60 mm sideways; rotate 360 +- 3 deg, < 50 mm end
drift AND never > 120 mm from the start during the turn (WARN > 75 mm; wrong offsets cancel over a full turn - turn
it about its centre). "X/Y went DOWN" = flip that pod direction in `LR1Hardware.PINPOINT_*_DIR` (also used by Pedro).

### Bench OpModes (group "LR1 Bench", BENCH_TESTS.md)

11 Dec: most of the finished benches below are hidden (`@Disabled`) - see "OpMode list" at the top.
`LR1 System Check (wiring)`, `LR1 S2 Ball Count`, `LR1 I6 Indexer Run-in + Speed Step`, `LR1 S-cal Shooter Speed +
Scatter`, `LR1 BL0 Blocker Back-drive Torque`, `LR1 BL1 Blocker 200 Cycles`, `LR1 Servo PWM-off Test`.
Review round 1 (11 Dec): `LR1 Kicker Jog` and `LR1 System Check` run the kicker ONLY while the gate is commanded
OPEN (Kicker Jog: Y; System Check: X on the kicker screen) and 0.12 s after that (`KickerGate`) - "open the gate to
run the kicker" on the screen otherwise.
`LR1 Scoop Jog` (6 Dec, "the servo does not bring the scoop down"): D-pad up / down = scoop position +-0.01, RB / LB =
+-0.001 (8 Dec: fine step to find the scoop TOUCH point - procedure in BioBuzzBot2 `docs/SCOOP_LIFT_PROPOSAL.md`;
position shown with 3 decimals) (PWM on, hold = repeat), A = go to DEPLOY, Y = go to STOW, B = PWM OFF (limp); the screen shows the position, the configured
STOW / DEPLOY values, the PWM state, the port 'scoop' is configured on and the time since the last command (time the
real swing: `SCOOP_PWM_OFF_S` = that + 0.15 s). Gamepad 1 or 2.
`LR1 Roller Calibrate (rollers EMPTY)`: the pit calibration the driver map needs to call the stack EMPTY (see the
driver map's STACK EMPTY rules) - run it with EMPTY rollers before matches and after any roller change.

* System Check: the turret only moves through the `Turret` subsystem (guard on, <= 0.15 power) and only once zeroed
  (X on the mark) = soft limits. Not zeroed it does not move, except on the bench / with the harness free while LB + RB
  are held with A / B: then at most +-20 deg of encoder travel from INIT. The scoop only moves with LB + RB held too.
* S-cal: target capped at 4000 RPM (`LR1Config.SHOOTER_MAX_RPM`); the `allowHigh` switch allows up to 5800 RPM for at
  most 20 s. The flywheel switches itself off after 120 s ON, and the shooter guard stops it if it gets power but
  does not turn (or turns backwards). Any OFF (Y, B, auto) stops the kicker at once; the blocker closes only after the
  kicker has been still for 0.30 s.
* Servo PWM-off test: the scoop takes part only with LB + RB + A held through every scoop move (letting go = scoop PWM
  off, left out); its PWM is off at the end.

### LR1 Motor + Drive Test (all motors) - by hand, first test after wiring

Config: `LR1_full.xml` next to this README = every LR1 name on its planned port (Pinpoint on CH I2C 1 like the old
robot). Copy it to the Control Hub `/sdcard/FIRST/` (adb push) or type the same names in "Configure Robot". Motors
that are not configured / plugged in show MISSING and are skipped. Robot ON BLOCKS first, shooter pointing BACK.

| Gamepad 1 | Does |
|---|---|
| Left stick / right stick X | drive forward-back + slide left-right / turn (max 50 %, hold LB = 25 %) |
| D-pad up / down / left / right | forward / back / slide left / slide right on its own (30 %) |
| hold A / B | collector rollers IN / OUT (60 %) |
| hold X / Y | indexer UP / DOWN (80 %) |
| LT / RT | turret one way / the other (max 25 %, only +-90 deg from INIT) |
| RB | shooter on / off (60 %, coasts, auto-off after 60 s) |
| BACK | stop everything |

Check for each: it turns the right way (see `LR1Config.expectedPlus`), the encoder counts UP with + power, the current
is small when nothing is jammed. Wrong direction = flip it in `LR1Hardware` / `LR1Config`, not in the wiring.

## LR1 AUTO (skeleton)

**8 Dec bug bash: HIDDEN (`@Disabled`) for the 13 Dec event** - its diagonal park crosses the HIVE envelope and the
partner's slot B, it has no in-flight watchdog and only ~1 in of wall gap (BB07 #1/#2/#4/#7). Use the PARK AUTOs.
Re-enable only after the route is replaced by `ParkPlan`'s lane legs and dry-run on an empty field.

INIT: turn the turret onto the alignment mark, HOLD X 1 s (turret still; the zero then carries into the TeleOp). The
start pose is `StartPoses` (13 Dec: rear on the audience wall, intake toward the HIVE; CAD, VERIFY). AUTO only shoots when every interlock passes (screen
"Shooting: OK"): blocker, kicker, indexer, shooter and turret configured, turret zeroed, no turret / shooter / indexer
fault. Otherwise it skips to PARK and shows why. A fault during the volley (turret guard, shooter guard, indexer
JAM / stall - the stall rule watches powers >= 0.15, so the 0.19 / 0.20 indexer powers are covered) stops the feed,
keeps the blocker RETRACTED until kicker and indexer are still for 0.30 s, then BLOCKs, and parks. Turret current is
read every loop (harness limit in the slow zone), indexer current while it is commanded, battery every 10 loops.
Feeding also waits for the turret aim (within 2 deg of the WANTED direction for 0.2 s; a CELL inside the 10 deg dead
zone around forward is never "aimed"); losing the aim stops kicker + indexer in the same loop, and so does the
flywheel leaving its ready band (no grace since 1 Dec: after each ball the feed waits for the flywheel). Shooting needs a healthy localization: Pedro follower started, Pinpoint READY, finite pose. This is
checked every loop in every step: a loss for 0.1 s latches LOCALIZATION_FAULT - the follower is stopped, the drive
motors get 0, the feed stops and the blocker closes on stillness; AUTO does NOT park (or drive at all) after that.
During the 0.1 s debounce the robot already holds still in its current step (no step change, no feed, no path start;
a park path in progress is cancelled and restarted from the real pose once healthy).
While Pedro is not tuned (`FORESIGHT_TUNED = false`) AUTO never drives: it
shoots only from the known start pose (pose within 2 in of it - placed exactly there) if the interlocks pass -
acceptable for testing only - then "parks" in place once the blocker is closed.

Blocker sequence (`BlockerSequence`): a back-off that does not reach -40 ticks in 0.5 s
(`BLOCKER_BACKOFF_TIMEOUT_S`, measure with 4 balls) = FAULT with the blocker never opened; the kicker runs only while the flywheel is ready (it pauses after every ball
until the speed is back); 0.40 s of KICKER-RUNNING time without the first dip = retry / BLOCKER?; 1.0 s of kicking
without a dip after a shot ends the volley; every close waits for 0.30 s of stillness. A ball out = `DipDetector`
(3 % below the best reading of the last 0.1 s). A healthy end of AUTO marks the pose as set for the TeleOp.

Ball count (`G407Counter`, owned by the TeleOp's `IntakeControl`): every grip / count edge stops the rollers IN until
a pack check confirms the count. Whoever owns the intake (TeleOp now, AUTO later) MUST run the pack check at once
whenever `packCheckWanted()` is true (indexer LOADING until the stack stalls, ~0.7 s, then `onPackReading`), or the
intake stays stopped. Grip reject (SOFTWARE_PLAN rules 1 + 2, fixed 1 Dec): BURST (held 0-1) held + grips in 0.3 s
reaches 4; SINGLE (held 2-3) a SECOND grip in 0.3 s; FULL any grip (before, one grip at held 3 - the legal 4th
ball - was rejected, so the robot could never fill to 4).

## LR1 PARK AUTOs (group "LR1") - no shooting

`LR1 PARK RED/BLUE` and `LR1 LEAVE BALLS + PARK RED/BLUE` (`auto/ParkPlan`, `auto/ParkSequencer`, `LR1ParkAutoBase`).
The turret never moves; Pedro drives.

INIT (gamepad 1): **A / B** = park slot (A = corner end of the LOADING ZONE, B = FLOWER end - the partner takes the
other), **start spot: UNCONFIRMED at every INIT** (8 Dec bug bash BB05 #1 - a wrong start drives through the HIVE):
**D-pad LEFT = CELL WALL** (tape mark on the audience wall in front of our up CELL, 13 Dec: REAR bumper on that wall,
intake toward the HIVE, the TeleOp START pose), **D-pad RIGHT = ALLIANCE WALL** (tape mark midway between the FLOWER and
the LOADING ZONE, REAR bumper on our alliance wall, intake toward the HIVE); the screen shows the tape mark and the
intake direction. An unconfirmed start NEVER drives (and does not set the
pose for the TeleOp). **D-pad up / down** = wait 0-20 s, **HOLD X 1 s** = turret zero on the mark (for the TeleOp).

* PARK: waits (default 0 s), drives straight FORWARD off the wall (24 in; LEAVE), then parks.
* LEAVE BALLS: preloads per G304.G - **all 4 on the floor, EACH ONE touching the robot, all fully on our alliance
  side** (e.g. 2 along each side of the robot, out from the wall; none in front of the intake). It drives straight
  FORWARD off the wall at once (never pushes them), waits (default 15 s, from the AUTO start) so the partner can collect them,
  then parks. ALLIANCE-wall start + slot B: put the balls on the FLOWER side (slot B is on the LOADING ZONE side).

Route (13 Dec): forward off the wall -> `AutoField.LANE_X` (between the HIVE and a partner in the other slot, turning
90 deg the short way to heading 0) -> along the lane -> straight BACK into the slot, rear 3 in off the wall (LEAVE still
counts). A 0.1 s
localization loss stops the robot for the rest of AUTO. 8 Dec bug bash (BB05 #3/#4): a leg still driving after 6 s,
or the robot more than 8 in off its leg's line (also checked before a leg starts / restarts after a localization
dropout, and while it waits after leaving the wall), = FAULT: it stops and NEVER skips ahead to the next leg; the drive is
cut at 28 s from PLAY on the AUTO's own clock wherever it is (the follower is not updated on / after that loop). The old pose is invalidated at INIT; only a NORMAL, healthy end
(not an exception) marks the pose as set for the TeleOp (TeleOp INIT HOLD A then is refused - it would overwrite it). Log: `/sdcard/lr1/park_*.csv`. VERIFY on the field: both start poses on the tape, the slot rows.

## FLOWER collect (11 Dec, branch auto-scoop) - AUTO + TeleOp "LR1 Scoop Flower"

The scoop now sits on hard stops both ways. One pure, unit-tested sequence (`auto/FlowerCollect`) is used by a NEW
AUTO and a NEW TeleOp; the PARK / LEAVE BALLS AUTOs, MANUAL and RED / BLUE are not changed.

**The sequence** (robot square to a FLOWER at the DEPLOY STATION: tracking centre 22.3 in from the FLOWER's wall,
intake bumper ~6 in from its ring): SETTLE (robot still, max 1 s, else refused) -> DEPLOY (scoop DOWN; PWM off 1.0 s
later, it rests on the bottom stop) -> IN (collector 0.8 + indexer at the STORE power 0.4 into the LOCKED gate, creep
in until CONTACT = the scoop's stop face on the FLOWER) -> 3 x WIGGLE (back 2 in, in again; yaw 0 / +4 / -4 deg) ->
DWELL 0.6 s -> BACK_OFF to the station (collector + indexer still on) -> STOW (collector + indexer OFF, scoop UP).
Safety, every loop: flywheel 0, kicker 0, gate LOCKED; the indexer only ever gets the store power (never the 0.9 shot
feed) with MANUAL's packed-stack rule (stalled 0.1 s -> rests 0.3 s, before the 0.3 s stall guard can latch a JAM;
event-13dec merge: "stalled" = |speed| < 45 t/s, the still threshold, so a parked -20 / 0 / +20 encoder packs too);
no feed and no drive while the scoop swings; no wheel above 0.25 (creep 0.15 = ~0.3 m/s under the hub's speed
control); a move with no progress for 0.3 s (the stop face on the FLOWER) ends - it never keeps pushing. Ends early
(-> back off, stow): 6 s after IN began (time cap), the AUTO deadline, 4 balls (only when a count is known - none yet,
see open items), a collector / indexer JAM (feed off at once). Pose lost 0.25 s while driving / cancel near the FLOWER =
drive 0, scoop DOWN limp until clear (review round 1 below).

**LR1 AUTO COLLECT FLOWER + PARK RED / BLUE** (group LR1, `LR1FlowerAutoBase`, `FlowerAutoSequencer`, `FlowerPlan`).
The robot starts **EMPTY** and collects at the FLOWER - **no balls are placed around it** (11 Dec coach: not combined
with the LEAVE BALLS preloads). INIT =
the PARK AUTOs': A / B slot, D-pad LEFT = CELL WALL / RIGHT = ALLIANCE WALL (unconfirmed = never drives), D-pad up /
down = wait (clamped so the worst case still parks by 27 s; the max is on the INIT screen), HOLD X 1 s = turret zero.
Route: back straight off the start wall **6 in** (`BACK_OFF_CELL_IN` / `BACK_OFF_ALLIANCE_IN`, was 24 in for the
preloads: 5 in is the smallest whole inch that keeps every leg clear and lets the robot turn in place to any heading
there, + 1 in margin), then ONE Pedro leg straight to the deploy station (the ALLIANCE-wall slide along the wall and
the CELL-wall detour via the old station are gone: from 6 in out the diagonal clears the HIVE), the collect, then the
PARK AUTO's lane into the slot. Model: the approach is ~0.8 s (CELL WALL) / ~1.1 s (ALLIANCE WALL) shorter. FLOWER = **ours on our ALLIANCE WALL** (RED FLOWER_3 x -68.1 y -23.4, column 1 R2/R3 seam; BLUE
FLOWER_4): nearest to both starts, on our side, at the audience end of our wall - the opposite end from the LOADING
ZONE where the partner parks - and the park drive from it is the proven lane. The rear-wall FLOWER is behind the HIVE
next to the LOADING ZONE traffic and ~30 in further. **Tell the partner: we use the alliance-wall FLOWER from ~3 to
~13 s (+ the INIT wait); stay off the audience half of our wall.** Time (model, worst case = collect to its cap): ~20-21 s with wait 0;
the full software sim parks at ~10 s. 30 s: the collect starts only if now + its worst case (12.2 s) + the park
estimate fits 27 s (else skipped: straight to PARK), and its back-off is forced early enough (deadline = 27 s - park
estimate - 2 back-offs - stow) that the park still ends by 27 s. All ParkSequencer
rules (6 s leg timeout, 8 in corridor, latched localization loss, 28 s drive cut - also checked at the collect's own
drive writes). A fault while the scoop is down: drive 0, collector off, scoop limp (UP only if clear of the FLOWER). Log
`/sdcard/lr1/flower_*.csv`. Tests (`FlowerAutoTest`): every leg + the wiggle at EVERY FLOWER clear of walls / whole
HIVE / FLOWERs (body 0.5 in from its own FLOWER, also with a 0.5 in overshoot), the back-off is the smallest clear
whole inch + 1 in (every value inside the margin clear incl. a turn in place, 2 in less is not), a partner on the ALLIANCE-wall start >= 1 in, the 30 s budget for every start / slot / max wait, a full
kinematic sim of all 16 combinations (DONE before 28 s, parked within 1 in, every real pose clear).

**Review round 1 (11 Dec):**

* **AUTO: scoop UP at PLAY** (nothing moves in INIT, as MANUAL's blocker; the AUTO starts on a wall start, never at a
  FLOWER): the first loop commands STOW and nothing drives for the swing (0.62 s) - a STOP mid-collect may have left
  it down. (Scoop Flower: see round 2.)
* **Contact**: the creep and every "in" stroke aim 0.5 in PAST the planned contact (`CONTACT_OVERREACH_IN`) and end
  only on contact (no progress for 0.3 s = the stop face on the FLOWER), past the planned contact (tolerance 0.15 in
  - "no stop face", counted), or the 1.5 s timeout - never 0.5 in short. The end reason shows "stop face n/4". DWELL
  is drive 0 (no push).
* **Never stow AT the FLOWER**: B / X / a stick takeover / an AUTO fault / a pose loss / the manual cap near the
  FLOWER = **CLEAR_WAIT: scoop DOWN with its PWM OFF (limp)**, collector + indexer off. It lifts by itself once
  CLEAR (3 in back from the contact line, or backed 3 in since the stop, `STOW_CLEAR_IN`) and still. AUTO: drive 0;
  a pose back = one controlled back-off, then stow; no pose / an AUTO FAULT = it stays limp (screen "SCOOP DOWN
  (limp)"). TeleOp: the driver drives (slow) - back away and stop, or **B / X again = lift now**.
* Scoop down = **no wheel above 0.35** whatever the input (D-pad 0.85, L3, sticks).
* `MotorGuard` (shared): an unread current loop (NaN) no longer resets the over-current timer - only a fresh reading
  below the cut-off or a zero command does. The AUTO / Scoop Flower read every 3rd loop and the web ShootRig every
  5th, so a 4.5 A load never tripped there; MANUAL / RED / BLUE read every powered loop (unchanged: their timer was
  never reset by NaN while powered; a zero command resets it as before).

**Review round 2 (11 Dec):**

* **Scoop Flower at PLAY: scoop state UNKNOWN** (a STOP at a FLOWER may have left it down AT the ring): nothing is
  commanded (it stays limp), the screen says "SCOOP STATE UNKNOWN: drive clear of any FLOWER, then press B to lift",
  no wheel above 0.35, A / X refused; **B** = lift (robot held still for the swing).
* The scoop lifts only from **STOW_SETTLE**: the wheels commanded 0 from the loop before, measured still (< 2 in/s,
  < 10 deg/s) and clear - a robot still reversing after a jam / back-off is never lifted (else limp after 1 s).
  A pose loss always goes limp (no pose = no "still" / "clear").
* Scoop Flower: **one button action per loop** (B > X > A > Y); B / X lift a limp scoop only if it was already
  waiting before that loop (B + X in one sample = one stop, not stop + lift).
* AUTO: a Pinpoint dropout during the COLLECT is recoverable (drive 0 while missing; limp after 0.25 s; the pose back
  = one controlled back-off, then it parks); only a loss of 2 s (`COLLECT_LOSS_S`) there is a hard FAULT. On the Pedro
  legs a 0.1 s loss still latches as before. Any dropout = the pose is not published for the TeleOp.
* `MotorGuard`: a zero command resets the over-current timer BEFORE the current sample is judged (a high sample on
  the loop the command goes to 0 belongs to the previous output: no trip).

**Review round 3 (11 Dec):**

* **Pose jump check** (`FlowerCollect.JUMP_*`): while a collect runs, a pose is accepted only within 2 in + 30 in/s x
  gap and 15 deg + 90 deg/s x gap of the last good one (the robot is commanded still while the pose is missing). A
  rebooted Pinpoint coming back at (0, 0, 0) = "POSE JUMP" hard fault: scoop limp, never drives or lifts on a pose
  again (AUTO: FAULT, robot stays; TeleOp: the driver drives, B / X lifts).
* Every lift (the TeleOp's first B, B / X again in CLEAR_WAIT) goes through the stop-and-settle step: wheels 0 from
  the loop before (the sticks are ignored meanwhile), measured still (no pose: 0.3 s of wheels 0), then the servo. Not
  still within 1 s = not lifted ("press B again").
* AUTO time budget: the collect's deadline now also budgets the stow-settle wait (worst case 12.2 s). A pose outage
  is NOT budgeted - decision: the one recovery back-off may only START while back-off + settle + stow + the park
  still fit by 27 s (`Inputs.recoverBy`); a pose back later = **no recovery: scoop limp, robot stays at the FLOWER**
  (not parked, nothing hits anything; the 28 s cut ends the AUTO). Sim: outages of 0.6-1.9 s at the latest collect
  either park before 28 s or stay put, never move after the cut.
**Review round 4 (11 Dec):** while the collect held the wheels (0 or its creep - never the driver) since the last good
pose, the jump envelope is capped at **4 in / 20 deg whatever the gap** (`JUMP_MAX_IN` / `JUMP_MAX_DEG`, TODO(robot
tune): coast + a nudge) - a ~2 s reboot to the Pedro origin is rejected on both alliances, every start / slot. Only a
TeleOp driver driving during the gap gets the speed envelope (2 in + 30 in/s x gap). An ACCEPTED return after a
dropout (> 0.1 s) may still be up to 4 in off: the back-off goes that much further back and "clear" needs that much
more room (sim: a 2.5 in / 5 deg return after 1.9 s still parks, the real scoop never lifts within 3 in of contact).
**Round 5 fixes (11 Dec) - made AFTER the final review round, NOT reviewed:**

* **No park on an uncertain pose:** any pose that comes back after a dropout (> 0.1 s) during the collect may be
  biased by up to 4 in, so the AUTO does the controlled back-off + stow and then **does NOT park: it stays put**
  (phase `NO_PARK`; screen / log "!! no park: pose uncertain after dropout"). This supersedes "the pose back = one
  controlled back-off, then it parks" in rounds 2-3. Sim: 0.15-1.5 s dropouts and +-3.8 in biased returns never
  cross a wall, the FLOWER or the stow clearance.
* **No inward stroke on a corrected pose:** an accepted return after a gap > 0.1 s during IN / WIGGLE / DWELL (also
  a short one, before the 0.25 s limp) ends the inward collection at once and goes straight to the controlled
  back-off (then the bullet above).

**Prompt strokes (11 Dec afternoon, coach; branch event-13dec - not reviewed yet).** (An "early deploy" - the scoop
down during the last approach leg - was tried the same afternoon and DROPPED by the coach: "not worth 0.6 s". The
AUTO stops, settles and deploys every time.)

* **Prompt strokes** (robot log `flower_20261211_131435`: WIGGLE_BACK 1.03 s, WIGGLE_IN 0.90 s). Found: (1) the P
  controller (0.05 power / in, min 0.04) commanded only 0.04-0.12 near the targets and backing out of the FLOWER
  drags - the robot crawled at 1-3 in/s; (2) the back stroke could only "arrive" once the heading drift (up to 2.8
  deg) was back inside 1.5 deg; (3) the back target was 2 in from the PLANNED contact, not from where the stop face
  stopped the robot (1.75 in instead of 2; in the 3-wiggle run `130827` the face was 0.9 in short and the first two
  back strokes moved 0.1 in, then ended "blocked" - those strokes looked fast but barely happened); (4) the in stroke
  waits 0.3 s of no progress to confirm the contact. Not a timeout and not the yaw (1 cycle = yaw 0). Fix: the
  strokes drive at >= 0.10 (`STROKE_KP_IN` 0.15, capped by the creep 0.20), arrive on the along error (0.25 in) with
  a 3 deg heading tolerance, the back stroke is 2 in from the real contact, and a contact is confirmed after 0.2 s
  once the stroke has made progress (a reversal at its start never counts). Sim with a 50 % drag and a 2.5 deg
  drift: back <= 0.6 s, in <= 0.7 s.

**Collect review round 1 + collector tail (11 Dec afternoon - not reviewed yet):**

* A contact needs >= 0.3 in of forward travel along the stroke to arm the 0.2 s timer (`STROKE_ARM_IN`); a stall more
  than 1.5 in short of the planned contact (`STALL_SHORT_IN`) is a failed stroke - the collect ends through the
  normal back-off, end reason "stroke stalled N in short of the contact".
* **Collector tail** (coach: "going back from the FLOWER the collector stops - that misses balls"; log 131435: off at
  STOW_SETTLE 8.61 s, the lift at 8.84 s): after a NORMAL end the collector (0.8) + indexer (store 0.4, pack rule,
  gate locked, kicker / flywheel 0) keep running through STOW_SETTLE, the lift and `COLLECT_TAIL_S` 1.5 s after the
  STOW command - into the first PARK leg (the sequencer keeps them on, then off). Off at once on any jam, fault, B,
  stick takeover, AUTO fault and at the 28 s cut. TeleOp: the same tail after A's collect; X's normal stop keeps them
  on through the limp-wait, the lift and the tail; B stops them (also a running tail). The old "no feed during a scoop
  swing" rule now only applies to the swing DOWN.
* **Review round 2:** TeleOp B after an X stop (scoop limp, feed still on in CLEAR_WAIT) stops the collector +
  indexer on that loop, then requests the lift (X again keeps them through the lift + tail). In CLEAR_WAIT the feed
  stops after `FEED_CLEAR_WAIT_MAX_S` 1.5 s whatever the lift does (the 20 s manual cap left the rollers running 60 s
  while the scoop waited to be clear).
* **Roller command dips** (0.40-0.73 during the strokes in log 131435): every dip is on a loop where the roller
  current is READ (every 3rd loop) - the `MotorGuard` taper: 0.40 = its floor (50 % of 0.8 at >= 4.0 A), 0.58-0.73 =
  3.5-3.9 A. These are real readings of a heavily loaded roller (a free roller draws < 0.9 A), not a false trip at
  0.8; on the other loops it gets 0.8 again (no reading = no taper), so the rollers saw ~0.67 on average for ~0.9 s.
  It was close to stopping the pickup: >= 4.0 A on consecutive read loops for 0.17-0.18 s, and 0.3 s trips the
  guard (rollers off 0.5 s, a second trip = JAM). Thresholds NOT changed. The AUTO log now has `rollerCmd`,
  `rollerAmps`, `rollerVel`, `rollerGuard` - next run: check the roller speed at 3.5-4 A, then decide (read the
  current every loop for an even taper, a lower stroke collector power, or a bench-measured threshold).

| Button | Job |
|---|---|
| **START of the OpMode** | scoop state UNKNOWN: drive clear of any FLOWER (no wheel above 0.35), then **B** = lift; A / X only after that |
| left stick / right stick X, D-pad, HOLD L3 | drive exactly as MANUAL (robot-centric); while the scoop is down no wheel above 0.35 (any input) |
| **A** | **AUTO COLLECT here**: square to the FLOWER, intake bumper ~6 in from its ring, hands off - the whole sequence above at the current pose (needs the Pinpoint; it is read, never reset). **Any stick / D-pad = stop, you drive**; near the FLOWER the scoop stays DOWN limp until you back away 3 in and stop (or B) |
| **X** | **MANUAL COLLECT**: scoop DOWN + collector + indexer ON, YOU drive in slowly and back and forth; **X again** = stop (scoop limp: back away 3 in and stop, it lifts), **X / B once more** = lift now (ends by itself after 20 s / a JAM) |
| **B** | stop: collector + indexer OFF; clear of the FLOWER scoop UP, near it scoop DOWN limp (back away, it lifts); **B again** = lift now |
| Y | clear a collector / indexer JAM |

Never shoots (flywheel / kicker off, gate locked; shoot in the match TeleOps). Log `/sdcard/lr1/scoopflower_*.csv`.

Tuning constants (`FlowerCollect`, all TODO(robot tune)): `WIGGLE_BACK_IN` 2.0, `WIGGLE_CYCLES` 1 (11 Dec), `WIGGLE_YAW_DEG`
4, `DWELL_S` 0.3 (11 Dec), `COLLECT_MAX_S` 6.0, `MANUAL_MAX_S` 20, `CREEP_POWER` 0.20 (11 Dec), `TURN_POWER_MAX` 0.15,
`MAX_WHEEL_POWER` 0.25, `KP_IN` 0.05, `KP_DEG` 0.01, `MIN_POWER` 0.04, `TOL_IN` 0.5, `TOL_DEG` 1.5,
`MOVE_TIMEOUT_S` 1.5, `BLOCKED_S` 0.3, `CONTACT_OVERREACH_IN` 0.5, `CONTACT_TOL_IN` 0.15, `STOW_CLEAR_IN` 3; strokes
(11 Dec afternoon) `STROKE_KP_IN` 0.15, `STROKE_MIN_POWER` 0.10, `STROKE_TOL_IN` 0.25, `STROKE_TOL_DEG` 3,
`CONTACT_BLOCKED_S` 0.2; powers `COLLECTOR_POWER` = MANUAL's 0.8, `STORE_POWER` = MANUAL's 0.4.
`FlowerPlan`: `DEPLOY_STATION_IN` 25.3 (22.3 + `DEPLOY_STATION_BACK_IN` 3, 11 Dec) / `CONTACT_IN` 17.2 (SOFTWARE_PLAN
C3r numbers, as the Dry Run), `BACK_OFF_CELL_IN` / `BACK_OFF_ALLIANCE_IN` 6 (11 Dec, was 24), `DRIVE_SPEED` 0.8
(11 Dec). `FlowerCollect` (11 Dec afternoon): `STROKE_ARM_IN` 0.3, `STALL_SHORT_IN` 1.5, `COLLECT_TAIL_S` 1.5,
`FEED_CLEAR_WAIT_MAX_S` 1.5.

Robot test checklist (practice FLOWER with 4 POLLEN, robot EMPTY, then on the field):

1. LR1 Scoop Flower, robot on blocks: X -> the scoop swings down and rests on the bottom stop (PWM OFF after 1 s),
   collector IN, indexer IN slowly, gate stays LOCKED, kicker + flywheel still; X -> scoop UP. B does the same.
2. On the floor, X: drive in by hand, back and forth - does it take all 4 POLLEN? Note what worked (stroke, yaw).
3. A at the deploy station (bumper ~6 in, square): it creeps in, the stop face meets the ring without pushing the
   FLOWER (G418: light contact only), 3 wiggles, backs off, scoop UP. Count the POLLEN taken; tune `WIGGLE_*`,
   `DWELL_S`, `CONTACT_IN` / `DEPLOY_STATION_IN` (log x / y / heading), `CREEP_POWER`.
4. A, then a stick at the FLOWER: it stops, the scoop goes limp (screen "SCOOP DOWN (limp)"), back away 3 in and
   stop: it lifts. A with the Pinpoint unplugged: refused, X still works. Scoop Flower STOP at the FLOWER, re-INIT,
   PLAY: nothing moves by itself; drive clear, B lifts it. AUTO STOP mid-collect, re-INIT on the start, PLAY: the
   scoop goes UP before anything drives. AUTO with the Pinpoint unplugged for ~0.5 s at the FLOWER: limp, then
   backs off, lifts, parks.
5. Hold a POLLEN in the rollers until the guard trips: feed off at once, back off, scoop UP, "COLLECTOR JAM".
6. 4 POLLEN collected: the stack packs on the gate, the indexer rests / retries, no INDEXER JAM.
7. AUTO COLLECT FLOWER + PARK on an empty field, both starts, both slots, wait 0 and max: parked < 28 s (log `t`),
   robot EMPTY and no balls around it, backs 6 in off the wall and turns clear of the wall, never touches the HIVE or
   the FLOWER body; then the TeleOp shoots what it collected.
8. Partner rehearsal: their route keeps off the audience half of our wall.

Open items: no proven ball count (G407 grip / pack counts not verified on LR1) - the collect stops by its 6 s cap
(AUTO) / X or 20 s (TeleOp), `balls` is wired for when one exists; POLLEN size assumed 5 in; DEPLOY / CONTACT
distances and the creep gains are design numbers until step 3; the 6 in back-off (was 24) is from the footprint
tests - check the first turn on the robot.

## LR1 TeleOp MANUAL (backup) (group "LR1")

For testing and as a match fallback when the main TeleOp cannot be used (turret not zeroed, Pinpoint / camera / pose
problem). **No pre-checks**: INIT (shooter pointing to the BACK), PLAY, drive. The main TeleOp is unchanged.

6 Dec (evening): the **common button map** below (same button = same job as TeleOp RED / BLUE), brain in the pure,
unit-tested `ManualLogic`. One driver on **gamepad 1 or 2** (merged, `DriverPad`). The first screen line is
**"Last button: ..."**: what the last press did, or exactly why it could not (e.g. "RB -> indexer IN (store) - can't
shoot: shooter not configured"). Every loop's buttons and outputs are logged to `/sdcard/lr1/manual_*.csv` (8 Dec:
also `shooterAmps`, `shooterDiag`, `headingDeg` (Pinpoint, empty = none) and the 4 drive powers `FL FR BL BR`).

### Shooter NO SPEED fault: what it means (8 Dec, every OpMode with the flywheel)

7 Dec: in 6 MANUAL runs the flywheel was commanded 2600 RPM, read 0 RPM and the shooter guard stopped it after ~1 s;
the same code spun up normally in the other runs. No code cause was found (controller output saturates at 1.0 from a
standstill, the guard only stops it after the fault). In 5 of the 6 runs the encoder still saw small motion after the
fault (+-43..257 RPM: the encoder was alive), so the motor most likely got NO POWER: a loose cable in the turret
harness. The guard now reads the shooter current EVERY loop while the speed stays low under power and says which:

| Current while powered (no-speed window, 0.5-1.0 s after the spin-up starts) | Screen / log (`shooterDiag`) | Fix |
|---|---|---|
| any reading < 0.3 A (also one drop-out) | NO CURRENT = POWER CABLE (M-SHO) / port (`POWER_CABLE`) | reseat M-SHO (CH motor port 3), check the harness |
| current flows (mean < 7.5 A, or falling), encoder ~0 (<= 50 RPM) the whole window | current normal but 0 RPM = ENCODER CABLE (E-SHO) (`ENCODER_CABLE`) | reseat E-SHO (CH encoder port 3) |
| current flows, encoder reports motion but < 10 % of the target | LOW SPEED (`LOW_SPEED`, cause unknown) | check the belt / flywheel drag |
| mean >= 7.5 A and not falling (stalled), or > 8 A for 1 s while running | HIGH current + 0 RPM = JAMMED (ball / belt) (`JAMMED`) | free the flywheel / belt |
| speed below -50 RPM (one -43 RPM count is noise) | turning BACKWARDS (`BACKWARDS`) | motor leads / direction |
| > 8 A for 1 s while turning at speed | HIGH current while turning (`OVERCURRENT`) | binding / rubbing flywheel |
| no reading | no speed, current not read (`UNKNOWN`) | check all of the above |

The diagnosis takes the "Last button" line ("SHOOTER FAULT -> shooter FAULT: ... - fix it, then tap Y") and the full
reason with the current is on the "!!" line. **Tap Y** after the fix: the guard is re-armed and the flywheel
spins up again at once if it is still ON / aim is still on - no OpMode restart. Review limits: only a LATCHED fault is
re-armed (taps with no fault do nothing), at most **3 re-arms per OpMode run** (never given back), EVERY trip only
5 s after it (whatever its label - the label is only for troubleshooting), and **only Y** re-arms the shooter (B
clears the other faults and turns the flywheel off, using no re-arm); a refused Y says why on the "Last button" line. VERIFY the 0.3 A / 7.5 A thresholds
on the bench (unplug E-SHO; hold the flywheel).

### Common button map (every LR TeleOp: RED, BLUE, MANUAL)

| Button | RED / BLUE (driver map) | MANUAL (backup) |
|---|---|---|
| left stick / right stick X | drive (FIELD-centric with a pose) / turn | drive (always ROBOT-centric) / turn |
| HOLD L3 | slow drive while held | same |
| D-pad (hold) | 8 Dec: drive at 85 % (`DpadDrive.DPAD_SPEED`, fastest wheel), **the right stick X still turns**; release = the D-pad part ramps to 0 over 0.3 s (`DPAD_STOP_S`; the left stick takes over at once); B / START = 0 at once | same (robot-centric); HOLD BACK also stops it at once (turret chord) |
| RT / LT (hold) | intake IN / OUT | same |
| RB hold | indexer IN (stores - also with no / an unzeroed turret) while the flywheel is off (aim off / no pose) | indexer IN (stores) while the flywheel is OFF |
| **RB TAP** (7 Dec) / **RB HOLD** (MANUAL, 11 Dec) | **SHOOT ALL** with aim on (flywheel spinning): once the blocker is open (it opens by itself when every gate passes) the indexer feeds by itself until STACK EMPTY; a lost gate / a dip pauses it; RB again or B = stop | **HOLD RB = SHOOT** with the flywheel ON: the gate unlocks at once, indexer 0.9 + kicker 0.12 s later and at speed (pause below 85 %); **release = feed 0 at once, gate LOCKED once still (<= 0.15 s)**; LB = pause, B = stop |
| kicker (no button) | runs BY ITSELF only while the blocker is open AND every gate passes (aimed, in range, flywheel ready, slow, LOAD RANGE ...): never an unaimed ball | 11 Dec: **only while shooting with the gate open** (RB held, at speed) - never while the gate is LOCKED |
| LB (hold) | indexer OUT | same |
| X | AIM ON (flywheel + turret track the CELL) | flywheel ON at the preset (turret stays) |
| B tap | the press: AIM OFF + flywheel off; released within 0.4 s: turret home + clear faults (never a turret fault: Y) | flywheel OFF + turret stop + clear faults (not the turret trip: Y) |
| HOLD B 1.5 s | pose reset: robot STILL on the start mark (a long B does no tap action; the turret stays) | - |
| A | scoop OUT / IN (one press; first press = OUT) | same |
| Y | clear faults (later: automatic FLOWER pickup) | same |
| START tap | switch target CELL AUDIENCE / REAR (held > 1 s = nothing) | nothing |
| BACK | FIELD-centric (stick up = away from you) <-> ROBOT-centric (stick up = where the robot points) | HOLD BACK + D-pad left / right = turret by hand |
| R3 | forward reset: stick up = where the robot points NOW | RPM preset NEAR 2600 / MID 2750 / FAR 2880 |

MANUAL details (11 Dec: HOLD-TO-SHOOT, as the "LR1 Shoot Test (web)" ShootRig the team tested and accepted on 10 Dec):

* **RB HOLD = SHOOT** (a PRESS made with the flywheel ON; a press made with it off stays a store until released - X
  does not turn it into a shot; no store at all while the flywheel is ON): the drop gate UNLOCKS at once (no back-off,
  no dwell - `ManualFeed.holdToShoot`; the OpMode writes an UNLOCK before any feed power); review round 1: indexer
  and kicker stay 0 for `ManualFeed.OPEN_DELAY_S` = 0.12 s after the unlock (the lock's travel - TODO bench-verify),
  then indexer **0.9** (`ManualFeed.feedPower`, was 0.8) + kicker start once the flywheel is at speed (>= the two-sided ready band continuously for 0.15 s, dip detector settled) and then run
  NON-STOP through every ball's dip. The one pause left (kept from 10 Dec): the flywheel below 85 % of its preset (a
  4-ball volley sags 2600 -> ~1450 RPM) - the gate stays open, feed + kicker wait, on again at 90 %. **RELEASE RB
  (and B, a fault, the flywheel off) = indexer + kicker 0 in the SAME loop; the gate stays open until a NEW indexer
  reading is still (< 45 t/s) AND the kicker has coasted `ManualFeed.KICKER_COAST_S` = 0.10 s since its FIRST ZERO
  write (review round 3: stamped with a fresh clock at the release / B / fault / LB-pause loop's real write) (review round 2, TODO bench-verify) - or `ManualFeed.HOLD_CLOSE_MAX_S` = 0.15 s after the zero write - then
  LOCKs** (review round 1: no pinch on a coasting stack; the lock is written after the zero feed powers). Pressed again
  while it is still closing = feed at once if the FIRST unlock is already 0.12 s old, else it waits for the rest of the
  0.12 s (review round 2: tap / release / re-press). The 0.12 s counts from the REAL unlock write (the OpMode reads a
  fresh clock right after the servo write: `ManualLogic.unlockWritten`). Then 0.3 s settle (no store, no new shot).
* **Kicker ONLY while shooting** (11 Dec): it runs only in FEED with the gate open and the flywheel ok - never while
  the gate is LOCKED (running it pushed the stack onto the lock; the printed lock broke once on 10 Dec). A ball resting
  on the kicker therefore waits for the shot. Kicker direction: `LR1Config.KICKER_REVERSED = true` (applied in
  `LR1Hardware`, every OpMode).
* **LB while RB is held** = pause (indexer + kicker 0, the gate stays open; the at-speed start check runs again on LB
  release). **B** = flywheel OFF and the shot ends (gate LOCKED at once). Any fault (shooter / indexer / roller JAM,
  turret trip, a device missing) ENDS the shot; clearing it never resumes it - a fresh RB press does. No shot starts
  while the scoop swings or within 0.3 s of a close. The old RB-TAP SHOOT ALL (STACK EMPTY by travel, the 1.5 s
  no-ball fallback, the 8 s cap, RB again = stop) is gone from MANUAL.
* Sim (`ManualSimTest`, flywheel already at speed): press -> feed 0.14 s (0.12 s open delay + a loop), 4 balls out
  0.42 s after the feed started (press -> ball 4 0.56 s); pressed before speed the spin-up comes first (~1 s). The sim
  fails any LOCK on a stack moving >= 45 t/s within 0.15 s of the feed stop and any feed within 0.12 s of the unlock.
* **RB hold with the flywheel OFF** (or with no shooter: the flywheel is not commanded) = store. Review 10 Dec: only
  with the flywheel commanded OFF AND measured below `ManualLogic.STORE_MAX_RPM` (300 RPM; an invalid reading = no
  store - B + RB at speed waits for the spin-down); NEVER with the flywheel ON (e.g. RB pressed under LB, LB released:
  no store). Indexer IN 0.4, blocker closed, it never opens. A SHOOT press stores nothing until RB is released.
* Review 10 Dec, still valid: MANUAL reads every hub's bulk data once at the loop start (`LR1Hardware.refreshBulk`);
  a FAILED read (`LynxModule.BulkData.isFake`) makes that hub's indexer / flywheel values invalid (never "spun down"
  for the RB store). The old CLOSING rules of `ManualFeed` (0.3 s still, stale-sample checks, 11 Dec: LOCK at the 1 s
  cap with "GATE LOCKED BY THE 1 s CAP" instead of holding the gate open) stay in the class and its tests but MANUAL
  no longer uses CLOSING.

Turret by hand: 0.25 power. 8 Dec bug bash (BB03 #2/#5, BB04 #1): with a turret zero CARRIED from AUTO / an earlier
OpMode (`TurretZeroMemory`, encoder unchanged) the limits are ABSOLUTE - the soft limits -90..+90 deg with a 5 deg margin (-85..+85)
(`TurretMath`) - and the zero is kept up to date for the next OpMode; with no carried zero only +-120 deg from where it
was at INIT (moving it then cancels any zero). Encoder watchdog: powered 0.3 s with < 3 deg of motion = "TURRET
ENCODER?" trip (check E-TUR; Y clears the trip but the jog stays OFF for the rest of the OpMode and the carried
zero is voided; a cleared CURRENT trip keeps the absolute limits - the range is never widened). Only a NEW D-pad press made with BACK held jogs: BACK pressed during a D-pad
dash stops the dash and does NOT jog; a D-pad press used for the turret stays the turret's until released (letting go
of BACK first does not drive). After the blocker closes the indexer waits 0.3 s (`ManualFeed.CLOSE_S`); no shot starts
while the scoop swings; > 2 A for 0.25 s = trip (only Y clears it).

8 Dec bug bash, MANUAL: RB store on a FULL stack uses the RED / BLUE packed-stack rule (stalled 0.1 s -> indexer rests
0.3 s -> tries again; "stack packed" on the RB line; 11 Dec: stalled = |speed| < 45 ticks/s, see "Still threshold") - a sustained RB no longer latches INDEXER JAM (BB03 #1). A DEAD
indexer encoder (E-IDX) reads 0 speed: that looks like a packed stack in store, and while shooting the stall guard
latches INDEXER JAM (pit: "INDEXER JAM with no load = check E-IDX"). At speed = the
two-sided ready band of RED / BLUE (`ReadyGate.shooterInBand`, 1.5 % + 1 count; the presets no longer overlap) and
the default dip band. The "kicker" line shows the real command ("off (runs only while shooting)" when at speed but not shooting).
A crash closes the blocker only once the feed is still (as RED / BLUE) and the log is closed in `finally`. Scoop: PWM off
`SCOOP_PWM_OFF_S` (1.0 s) after OUT, IN keeps holding.

## LR1 TeleOp RED / BLUE (group "LR1") - competition TeleOp

One driver, **gamepad 1 or 2** (merged: a controller registered with START + B as gamepad 2 works too). Pick the OpMode of your alliance (HIVE, start mark and "forward" come from
`teleop/FieldConstants`; the start mark is `localization/StartPoses` - the ONE start-pose source, also used by AUTO).

**INIT** (gamepad diagram on the screen; a button already held when INIT / START begins must be released first):

* **HOLD X 1 s** = the turret is ON the alignment mark (zero) - only if it has no zero in this power cycle (after
  AUTO it is carried: check the lines) and only with the turret still.
* 8 Dec bug bash (BB02 #9, G403): INIT never moves the blocker (AUTO may have left it limp anywhere); BLOCK is
  written right after PLAY, and the 0.3 s close settle counts from that write (RB held through PLAY waits). Same in
  MANUAL. PLAY also hands the AUTO pose to this TeleOp (`PoseSession.consumeAutoCarry`): a later TeleOp of the same
  power cycle may HOLD A again.
* **HOLD A 1 s** = the robot is STILL on the start mark (refused while the Pinpoint measures > 2 in/s; 8 Dec: also
  refused, with a message, while a HEALTHY pose carried from AUTO is in use - the robot left the mark): Pinpoint IMU
  recalibration (goBILDA `resetPosAndIMU`), then - >= 0.3 s later and READY again - the start pose (`setPosition`);
  the pose is unhealthy meanwhile (fused and Pinpoint-only localizer alike). The pose counts as "set" only after A, a pose reset (HOLD B 1.5 s; old map: L3 + R3), or an LR1 AUTO of this power cycle that ended
  with a healthy localization (`PoseSession`); until then it is UNHEALTHY: robot-centric drive, no auto-aim, no shots.

### Driver map (5 Dec + review round 1, 6 Dec common map, `DriverMapLogic`, `LR1TeleOpBase.USE_DRIVER_MAP = true`)

Every press is answered on the screen, first line **"Last button: ..."** (e.g. "X -> AIM ON - can't aim: turret not
zeroed, no pose (HOLD B 1.5 s on the start mark)", "B -> AIM OFF, flywheel off, turret home, faults cleared").

| Gamepad 1 or 2 | Does |
|---|---|
| left stick | drive + slide, **FIELD-centric** (robot-centric while the pose is unhealthy / not set) |
| right stick X | turn |
| HOLD L3 | slow drive (35 %) while held |
| RT (hold) | rollers IN |
| LT (hold) | rollers OUT (reverse) |
| RB (hold) | indexer IN - stores balls behind the closed blocker (a STORE press: made with aim / the flywheel off, or with LB held; it keeps storing until released. A SHOOT press never stores - not while it waits for the gate, not after its volley ended, until released). Stores also with no turret / an unzeroed turret / a turret fault that voids the zero (unknown angle); holds when the turret angle is KNOWN (zeroed; also with a CURRENT fault, whose zero stays trusted) to be outside the LOAD RANGE (90..270); stops by itself on a packed stack (rests 0.3 s, tries again). A press made with the flywheel off stays a store until released (X does not turn it into a volley) |
| **RB TAP** (7 Dec) | **SHOOT ALL** (aim on, flywheel spinning): tapped before the gates pass it waits; once the blocker is open (it opens BY ITSELF when every gate below passes) the indexer feeds by itself - nothing held - and runs the rollers IN gently for 0.3 s after the opening / each ball (a ball left in their grip comes in too), until STACK EMPTY (then the blocker closes, no reopen until RB / X again). A lost gate or a dip pauses it (the blocker closes after 1.0 s of pause and reopens by itself when the gates pass again: the volley goes on). Ends also on ANY fault - FEED STUCK / BLOCKER? / back-off, turret / shooter / indexer / roller fault, a lost device or turret zero (clearing it with Y NEVER resumes the volley: the blocker stays shut until a fresh RB tap / X) - aim off, or `volleyMaxS` = 8 s after the tap (absolute: waiting for the gates / paused counts; then closed until RB / X). **RB again = stop** (feed stops first, the blocker closes when still; stays closed until RB / X) |
| kicker (no button, 7 Dec) | runs BY ITSELF while the blocker is OPEN and every gate passes (aimed, in range, flywheel ready for the current target with a settled dip baseline, slow, LOAD RANGE ...); stops in the same loop when any gate is lost, in a dip, during a scoop swing, on any fault / interlock. A ball is never launched unaimed in RED / BLUE |
| LB (hold) | indexer OUT (only while the blocker is closed and settled) |
| D-pad (hold) | **85 %** (`DpadDrive.DPAD_SPEED`: the fastest wheel of the translation; the turn is added, then all scaled so no wheel is above 1.0), FIELD-centric (up = away from the driver; robot-centric while the pose is unhealthy); 8 Dec (coach): the **right stick X still turns** while held, the left stick is ignored; release = the D-pad translation ramps to 0 over **0.3 s** (`DPAD_STOP_S` - no instant stop that swings the robot; the right stick keeps turning, the left stick out of its deadband takes over at once); B press / START = the D-pad part 0 at once (a D-pad still held - or pressed in the same loop as B - drives again only after a PHYSICAL release; releasing START is not one) |
| A | scoop OUT / IN, one press, also while driving (the robot starts with it IN: first press = OUT). OUT refused while RB / LB / RT is held; any move refused while the blocker is not closed. "Balls may be inside" is only shown on the line (6 Dec: it could only be cleared by a STACK EMPTY of the shooting path, so the scoop was locked with no turret / shooter). PWM off `SCOOP_PWM_OFF_S` (1.0 s) after OUT (it rests on the stop); IN keeps holding. On the command loop and during the swing the indexer and the rollers are off |
| **X** | **AIM MODE ON**: flywheel to the shot-table RPM for the distance from the pose; the turret tracks the target CELL from the pose (no tag needed), also while driving. The blocker opens BY ITSELF only when every gate below passes - then the kicker runs by itself and an RB TAP shoots all |
| **B** (tap) | the PRESS = **AIM MODE OFF** (the turret holds where it is) and stops SHOOT ALL; RELEASED within 0.4 s = turret HOME + clear faults (as Y, but never a turret CURRENT fault - only Y re-powers the turret). A longer press is only the pose-reset hold below. blocker closes (kicker + indexer stop first, BLOCK once still), the flywheel keeps its RPM until BLOCKED (a ball on the coasting kicker gets a real shot and its dip is seen), then 0; HOME = the alignment mark (180, straight back) |
| **HOLD B 1.5 s** (robot still, no other button) | **RESET POSE**: the robot is on the start mark (the turret stays where it is; tap B = home). "Still" = Pinpoint speed <= 2 in/s AND turn rate <= 10 deg/s, each measured whenever the Pinpoint gives a number (also with the pose not set); without one: sticks idle 0.5 s |
| **START** (tap, released within 1 s, no other button) | **target CELL AUDIENCE <-> REAR** (the driver selects the UP CELL after a TIP; the robot does not sense it). Held longer = nothing (no accidental switch); START + A / B = Driver Station chords |
| Y | clear faults (later: automatic FLOWER pickup - no other job on Y): not while the blocker is open or RT / LT / RB / LB is held, at most every 2 s; turret CURRENT fault: only with a trusted zero, max 2 per run; ENCODER / LIMIT / JUMP: pit only |
| BACK | FIELD-centric (stick up = away from you) <-> ROBOT-centric (stick up = where the robot points) |
| R3 | forward reset: stick up = where the robot points NOW (drive frame only, the pose is not touched) |

**8 Dec bug bash changes (RED / BLUE):**

* **RB held with aim on STORES** while its SHOOT ALL still waits for the gates (blocker shut) - collecting with aim on
  no longer piles balls up in the rollers (BB01 F1). Once every gate passes the same press shoots (as before); the
  stillness wait before a back-off stops the store first. An RB press made while the pose is briefly unhealthy (RPM 0)
  stays a pending SHOOT request while RB is held, for at most 3 s (`rbPendingMaxS`); a fault, aim off, LB or a
  release cancels it.
* A **roller JAM closes an idle open blocker** (kicker + indexer stop first, BLOCK on stillness) so Y can clear it
  (BB01 F5).
* **B**: the feed stops at once (as before); released as a tap while the blocker is still out, the turret HOLDS until
  the blocker is shut, then goes HOME ("turret home once the blocker is shut") (BB01 F8).
* Y / B with nothing to clear says "no faults" - never a refusal text.
* The camera fusion gets NO turret angle (NaN) while the turret zero is not trusted or the turret guard is faulted
  (BB02 #7).

**Blocker gates** (review round 1): it opens only in aim mode with no interlock (devices, turret zeroed, no fault,
pose healthy, scoop not swinging) AND the turret aimed (AimGate 2 deg / 0.2 s) AND the CELL inside the turret range
(-90..+90) AND the turret inside the LOAD RANGE (shipped 90..270 - unreachable since 13 Dec, see the open question) AND the flywheel ready for the CURRENT
target with THIS loop's reading in the band and a settled dip baseline - all of it for 0.15 s in a row - AND robot speed <= 17.7 in/s, turn rate <= 60
deg/s, <= 35 deg off the CELL axis, distance >= 36 in (closer: the ball still rises). Beyond 78 in = warning only
(clamped RPM). Each failing gate has its own screen line (TOO FAST / TURNING / off the CELL axis / TOO CLOSE /
beyond the table / OUT OF TURRET RANGE / TURRET outside 90..270). NOTE: with these gates only a small zone in front of
each CELL opening is shootable (`DriverMapPedroAimTest` grid: 27-29 of 1356 poses per CELL "as they are"; most others
fail the 35 deg off-axis gate - drive into the cone in front of the opening).

Details (7 Dec: below, "RB feeding with the blocker open" = the SHOOT ALL feed started by an RB tap; RB HELD only
stores while the blocker is closed):

* Blocker sequence (as `BlockerSequence`, with manual feeding): indexer back-off (40 ticks, 0.5 s timeout = BLOCKER
  fault), readiness checked again (fails = BLOCKED, still backed off: the next try skips the back-off - the stack never
  walks down; the flag clears once the indexer brought it 40 ticks forward again), RETRACT, 0.71 s dwell, then the
  kicker. Rounds 30 / 31: a saved back-off is used only for a STILL stack (the stillness wait runs first, RB held off)
  that still has its clearance (RB may have pushed it forward since): else - also when the wait timed out while still
  moving - a fresh BACK_OFF first (the reference is kept: only the missing clearance is reversed). Round 32: "still"
  outlasts the encoder lag - the indexer commanded or seen moving within the last 0.08 s (`stillLagS`, VERIFY) is not
  still even if its late reading says 0 - round 33: and only after 3 FRESH encoder readings since then
  (`stillFreshReadings` MUST be >= the encoder lag in loops + 1 - a lag of 4 loops needs 5; VERIFY the hub's real lag;
  one long loop is no substitute for readings still queued); and a BACK_OFF completes only once no forward motion was seen for 0.08 s (a
  stack still advancing after the stillness timeout keeps the blocker closed and is reversed further; round 34: and
  only after `stillFreshReadings` fresh readings since the last FORWARD command - a reverse back-off command does not
  reset that count; round 35: while the clearance is reported but not yet confirmed by fresh readings the indexer is
  OFF - no over-travel on slow loops - and a shortfall in fresh readings resumes the reverse; round 36: the 0.5 s
  reverse-motion timer is PAUSED during that wait and continues from there when the reverse resumes; round 37: it
  counts REAL elapsed time - a slow loop or one long interval across the deadline faults, even if that update reports
  the clearance; round 38: only intervals with reverse power really APPLIED count - not while the indexer's MotorGuard
  is OFF / retrying; the 1.2 s cap is never paused). FEED STUCK's 1 s and the first-dip 0.4 s clocks count REAL
  elapsed time of their eligible intervals too (round 38: a slow loop does not stretch them; a pause still resets
  FEED STUCK). Round 34: CLOSING BLOCKs only once the indexer is still by the same fresh-reading rule (besides
  the 0.3 s without motion / dips); a dead encoder cannot hold it open: after `closeMaxWaitS` (1 s, VERIFY) it BLOCKs on
  the old rule. No new
  opening during the 0.3 s settle after a BLOCK. An aborted back-off keeps its reference: the next try
  only reverses the rest (never more than 40 ticks + coast in all). The stack counts as back at the kicker when the
  indexer is within 5 ticks of where it was before the back-off; a stack that does not come back (a jam) is caught by
  the FEED STUCK rule below (closes, Y clears) and the robot still counts as maybe loaded (never "empty"). The
  reference is kept through an active or interrupted back-off (its first encoder readings may not have moved yet) and
  cleared only after the indexer was driven forward back to it. LB (reverse) drops the reference and the "ball at the
  kicker" knowledge (the next aim does a fresh back-off; no first-dip demand) and remembers where it started: no
  STACK EMPTY before RB has brought the stack back there. FEED STUCK (the only jam rule, no history): RB feeding with the
  blocker open for 1.0 s without 5 ticks of forward indexer motion (the window restarts on real motion or when the feed
  stops; every stuck timer restarts on Y, on opening and on LB). No opening of any kind (back-off, the still-backed-off shortcut, or BACK_OFF -> OPENING) happens while LB is held, and BACK_OFF -> OPENING needs the full opening gate (incl. a settled dip baseline) steady for gateOkS (else BLOCKED, still backed off); it waits
  (RB load held, at most 0.4 s) until the stack is still in either direction, raises its reference while the stack
  still coasts up, and its 0.5 s timeout counts from the first real reverse motion (overall cap 1.2 s: a dead encoder
  still faults); the deadlines are checked before the travel, so a late sample never completes an expired back-off.
  STACK EMPTY is decided by verified forward DISTANCE, not time: with the blocker open and RB feeding (back at the
  kicker, not below where LB took the stack from), the indexer must travel the whole nip -> kicker path plus one ball
  pitch ((nipToKickerPitches + 1) x ballPitchMm x indexerTicksPerMm = ~970 ticks, from `TeleOpConfig`) BEYOND the
  highest position seen since the last dip, with no dip; rocking / standing still adds nothing, so RB taps against a
  jam never clear "balls may be inside". The distance restarts on every dip, on RT (decided before the check: a loop
  with RT intake never declares STACK EMPTY), on LB and on every opening. RB with the blocker open also runs the
  rollers IN gently (`TeleOpConfig.feedRollerPower` 0.3, VERIFY), so a ball left in the rollers' grip by a short RT tap
  is carried to the nip; the distance only starts counting after the rollers have run `gripToNipS` (0.3 s, VERIFY) in
  the window, so such a ball is in the indexer before STACK EMPTY can be decided. That gentle pull runs only for those
  0.3 s per window (each dip / RT / LB / opening / GRIP starts a new one): afterwards no new ball comes in without RT.
  GRIPS are seen by sensor, as in the old map's intake: roller current step (`gripThresholdA` 0.30 A, VERIFY at the
  gentle 0.3 power too) + roller speed dip, whenever the rollers pull IN (gentle pull or RT) and for two detector
  windows after they stop; a rising current (half the threshold) keeps the gentle pull running until the detector has
  decided, so a grip on the pull's last loop is still seen. A grip = "balls may be inside" and a new window (the pull
  runs 0.3 s after the LAST grip, no credit before). A rising current when the rollers STOP (RB / LB / B / the gate) or
  seen in the watch after they stopped also counts as a grip.
  PIT CALIBRATION (round 20) - the ONLY reference for "nothing in the rollers" (a robot cannot prove by watching its
  rollers run that they ran empty): bench OpMode `LR1 Roller Calibrate (rollers EMPTY)` (group LR1 Bench). The coach
  checks the rollers / intake mouth are EMPTY, A runs them from rest at the gentle-pull power (0.3) and at the RT power
  (0.4), 2 s each, and measures the free current, the free speed (SIGNED), the dead time (power on -> 5 % of the free
  speed), the spin-up time constant after it and the spin-up current per unit of speed deficit; B saves
  `roller_cal.json` in the LR1 folder (`CsvLog.dir()` = `AppUtil.ROOT_FOLDER/lr1` = `/storage/emulated/0/lr1`, which
  `/sdcard/lr1` points to - the CSV logs' folder; written to a temp file, synced, then renamed over the old one - a
  failed rename fails the save ("NOT SAVED") and keeps the old file; round 23: BEFORE writing, the JSON must read back
  to the same calibration and pass the TeleOp's own validation, else NOT SAVED) - refused without BOTH powers, outside the bench anchors (`TeleOpConfig.rollerFreeAmpsMax` 0.9 A at 0.3, scaled with
  the power; `rollerFreeSpeedMinFrac` 60 % of the nominal free speed - VERIFY on the bench), with a NEGATIVE speed
  (reversed roller encoder / motor direction: fix it first), without a measured spin-up, or when at the gentle-pull
  power the highest current actually READ in the run comes within `rollerTaperMarginA` 0.3 A of the MotorGuard's 3.5 A
  taper or the guard tapered during the run (the RT power is not held to that: its spin-up may taper on its own; every
  entry stores its finite peak and a separate `tapered` 0 / 1). A file in an older format (from before round 23 - none
  was ever written on the robot) is refused as unreadable: run the calibration again. A run whose readings were mostly
  unpaired aborts with "speed/current readings too far apart (hub slow)". The
  TeleOp refuses a malformed / truncated file (strict JSON: JSON number syntax, finite values) with "ROLLER
  CALIBRATION UNREADABLE". **Run it before matches and after any roller change** (rollers,
  belts, motor, gearing). The TeleOp loads it at INIT (INIT line "Rollers calibrated <date>"); clean pulls in play only
  REFINE it within 0.1 A / 5 % of the calibration (drift) - a drag can never become the reference. WITHOUT a (valid)
  calibration: STACK EMPTY still closes the blocker but never clears "balls may be inside" (screen "ROLLERS NOT
  CALIBRATED - run LR1 Roller Calibrate"). No learning pull any more: the gentle pull is
  always 0.3 s of rolling per window.
  Grips are judged against the calibrated level for the reading's power: the current beyond it AND beyond the
  calibrated spin-up current for the reading's speed deficit - the deficit counted as spin-up is capped by the
  calibrated spin-up curve at that time since the power went on (start deficit x exp(-age / tau) + 5 %), so a ball's
  slow-down is not explained away; kept also after the speed "settled" while it is still > 5 % below the free speed;
  with no calibrated spin-up current such a reading is no evidence either way. The 0.5 A startup allowance applies only
  for the calibrated dead time + 0.06 s after the power went on (TIME, not a number of readings - VERIFY). Round 21:
  every reading carries when it was READ and when its output segment started (`ProtectedMotor.lastAmpsT /
  lastAmpsSegT0 / lastAmpsCmd`, round 22: stamped with a monotonic clock AT the read / write itself; a segment starts
  when the command changes or the guarded output goes 0 <-> nonzero - a guard retry), so its age is right with late
  hub reads, slow writes and loop gaps, and a reading belongs to the commanded power (a MotorGuard taper changes only
  the applied power: no new segment, no new allowance, judged against the commanded power's level). A guard TAPER
  caused by a reading of a forward GENTLE pull (that reading's own commanded + applied power, turning in; after a
  reverse start - eject, then intake - only once 3 readings turned forward: the plugging transient is exempt) is
  itself a grip (the taper hides the grip's current). Round 23: the speed of a reading is acquired WITH its current
  (`ProtectedMotor.freshen` clears the bulk cache right before; a pair more than 10 ms apart has no speed and is not
  judged - the loop-start speed is never a substitute); the inward dwell counts only a finite POSITIVE roller speed
  (a reverse coast after LT earns none). Round 24: only loops with a JUDGED reading of the pull (current + its own
  paired speed) earn the clean dwell; a pull that turned but could not be judged may still let the window count (the
  blocker closes at STACK EMPTY) but never clears "maybe loaded". Round 28: the dwell is credited by the reading's
  OWN powered interval (its stamped power and paired speed): a reading taken under power counts even if it arrives
  after the rollers stopped; the first powered loop, whose reading is still from the unpowered interval, earns none.
  Round 29: the credit is the time between the reading's own READ stamp and the previous reading's (or the start of
  its powered segment), at most 0.1 s per reading - not the loop time, so a stalled loop after the shutoff adds
  nothing. STACK EMPTY waits while the pull's tail is unresolved (an unjudged reading pending): the tail is processed
  first (a judged reading resolves it; else the distance restarts). Round 30: the dwell credit belongs to the reading - a
  GENTLE-pull reading (its own commanded power) is credited once, even when it arrives after RB was released; round
  31: only a reading whose interval started after the window's last reset (an RT tap, a dip, LT ...) counts in it. The reverse-start
  taper exemption ends after 3 readings really turning forward (> 5 % of the free speed; standing does not count). Any
  OUTWARD roller motion (LT eject applied) restarts the STACK EMPTY window, incl. a fresh full gentle pull. Round 25:
  an inward reading with a current but no paired speed is UNKNOWN: "maybe loaded" at once (before that loop's scoop
  press); if the pull's readings end (or a new pull starts) before a later judged reading of it, it stays "maybe
  loaded" and only the window's DISTANCE (and clean dwell) restarts - rounds 26-28: NOT the inward rolling time; the
  gentle pull runs until the clean 0.3 s dwell is met or 1 s of inward rolling (judged or not; an interrupted one
  resumes on the next RB press), then stays off; the window's distance counts once 0.3 s rolled in, so the blocker
  still closes at STACK EMPTY with the note "roller readings not judged (hub slow?)"; after the spin-up (dead time + 0.06 s + 3 tau) such a reading a threshold over the calibrated level is a
  grip outright. LT on the very loop STACK EMPTY would be reached suppresses it (as RT does). A pull that started while
  the rollers turned out (the loop speed before it, round 28: CLEARLY - a small negative one is standing) - or whose
  first paired reading CLEARLY turns out (beyond 5 % of the free speed; a small negative reading is a standing rotor,
  judged at speed 0) - stays a "reversal" (no from-rest spin-up cap) across inward
  power changes (LT -> RT -> gentle) until 3 readings really turn forward; then the cap applies again from there. A spin-up from a REVERSE (eject, then intake) is not capped by the calibrated curve (plugging current). "Settled" = the mean speed
  of the last 3 readings within 4 % of the 3 before AND not rising by more than 2 %. Settled: a detector edge or a
  reading a threshold over the level (+ spin-up) is a grip (never a settled reference). Before settling: a detector
  edge (current step AND speed dip) is a grip when over the level + the allowance or there is no level; else the
  compensated excess over a threshold (+ the allowance in the first 0.06 s). Samples taken while the rollers still turn
  OUT after an LT reverse are skipped. Readings taken under power that arrive after the rollers stopped (a late hub
  read, also when the output is already reversed for LT: only an eject SAMPLE ends the watch, eject samples never
  count) are still watched, and the LAST of them is the stop reading, judged once no further powered reading arrives
  (no deadline): against THIS pull's settled readings (>= 3: half a threshold more current or 10 % less speed, or 3
  sigma of the pull's own noise if more) AND the calibrated level (compensated excess over a threshold, + a quarter of
  the allowance right after power-on). A stop-reading grip means "maybe loaded". BENCH VERIFY: the DC-motor spin-up
  current (the sim draws up to ~2.5 A from rest at 0.3, gone after ~3 tau), the speed noise and the roller velocity
  sign (positive with positive power - else no sample counts: the safe side).
  RB held through STACK EMPTY: no storage feed until RB is released and pressed again (holding RB through the close
  and the settle keeps "empty"; rounds 31 / 32: judged on the PHYSICAL RB - a START chord is no release, also on the
  STACK EMPTY loop itself).
  Each grip sample is ONE consistent reading: current, speed and the power applied when they were read
  (`ProtectedMotor.lastAmps / lastAmpsVel / lastAmpsPower`: read BEFORE the new write); without a paired speed the
  loop-start speed is used only if the power did not change, else the sample is skipped. Only inward samples (power >
  0) go to the detector (not the power-0 first reading of a pull); a reverse (LT eject) sample is never a grip and
  ends the watch. The applied power (`rollerApplied`) is kept for the dwell: the 0.3 s dwell counts only time the
  rollers really pulled and turned (the applied output after their MotorGuard - 0 while it is OFF / retrying - and >= half the free speed); the pull resumes after a retry. A robot
  WITHOUT rollers: the wait counts as met. FAULTED rollers (JAM): a ball may be stuck in their grip - the fault itself
  means "maybe loaded", the wait is never met (no STACK EMPTY), the volley can still go on / B still closes; "balls
  may be inside" stays until the fault is cleared (Y) and a clean window has completed. Working again = credit restarts,
  maybe loaded. All of this is judged BEFORE the scoop's A press of the same loop.
  STACK EMPTY has no time bound: a free-running empty indexer covers its distance in ~2 s, one that does not move
  trips FEED STUCK. Short RB taps (each release restarts the 1 s window) do NOT trip FEED STUCK either - the blocker then stays open until a gate, B or the pause grace closes it (7 Dec: an RB tap now starts / stops SHOOT ALL; LB held pauses its feed). "Ball at the kicker"
  (from a storage stall) is dropped once the stack goes more than 5 ticks past that stall place without a back-off
  (the stall was not at the kicker); Y does not clear it. Tested with indexer spin-up 0.1 / 0.25 / 0.35 s and a
  reading one / two loops old; the sim's rollers run at 87 % speed with a spin-up lag, 3 % speed / 0.05 A current
  noise and a DC-motor spin-up current (seeded). Open: any lost gate stops the kicker AND
  the indexer in the same loop; the blocker stays open up to 1.0 s (a steering correction / a ball's dip does not cost
  a full re-open), then closes. B / pose lost / out of range / a fault = close at once. A ball out = a flywheel dip
  (`DipDetector`, as ShootControl). A ball known at the kicker (the stack stalled there during storage) must give a
  dip within 0.40 s of kicker-running time - counted only once the indexer has brought the backed-off ball 40 ticks
  forward again (RB), so X without RB never trips it: none = RETRACT + dwell again once, then FAULT "BLOCKER?" (closes, Y
  clears). STACK EMPTY (the distance rule above): the blocker closes and does not reopen until RB or X is pressed
  again.
* CLOSING: kicker + indexer stopped first; BLOCK only after the kicker command, the indexer encoder AND the flywheel
  dips have been still for 0.3 s; both indexer directions stay off while backing off / opening / paused / closing and
  for 0.3 s after the BLOCK. The kicker has no feedback: the 0.3 s after its command covers its coast (sim: 0.15 s).
  **11 Dec: CLOSING never lasts longer than 1.0 s** (`DriverMapLogic.closeCapS` = `LR1Config.GATE_CLOSING_CAP_S`):
  then it BLOCKs anyway (the feed outputs are 0 all through CLOSING, so that motion is coast / encoder noise) and shows
  a fault "GATE FORCED CLOSED (1.0 s cap) while the indexer read X t/s" (or "with NO indexer speed reading" - review
  round 2: EVERY timeout close, also the `closeMaxWaitS` one with no still readings, is a forced close) on the warning
  line - it stays there (and in
  the teleop CSV's last column) until the gate opens again. AUTO (`BlockerSequence.capNote`): the same text on the
  Blocker line and in the auto CSV.
* **Still threshold (11 Dec, every OpMode):** a parked indexer encoder reads -20 / 0 / +20 ticks/s (one count), so the
  old "< 20" still test never passed and the gate hung open for 7 s on 10 Dec. "Still" / "moving" for the gate and the
  store pack rule is now `|speed| < 45` (`LR1Config.INDEXER_STILL_TPS`, `TeleOpConfig.idxStillTicksPerS`): RED / BLUE
  (CLOSING, the stillness before a back-off, forward motion, the store pack rule), MANUAL (pack rule), AUTO
  (`LR1AutoBase` / `ShootControl` -> `BlockerSequence`), `LR1Hardware.blockWhenFeedStill` (crash shutdown). 20 stays
  for MotorGuard's stall rule, the back-off DIRECTION test and the RED / BLUE pack rule with the gate OPEN (there a
  slow spin-up after each ball would read < 45 long enough to rest the feed - sim: a slow indexer fired 1 ball of 3).
  `BlockerSequence` (AUTO) and `ManualFeed` CLOSING are capped at 1.0 s too.
* **STOP does NOT close the blocker.** Checked in the SDK 12.0.0 bytecode: on a Driver Station STOP,
  `OpModeManagerImpl.callActiveOpModeStop()` first blocks "dangerous" hub writes (servo positions, non-zero motor
  power), runs the hub FAILSAFE (motors off, every servo's PWM OFF) and only then interrupts the OpMode; a servo
  write from our `finally` is NACKed (`CANCELLED_FOR_SAFETY`). So the blocker goes LIMP wherever it is at STOP. The
  `finally` (`LR1TeleOpBase.shutdown`) aims at one 0.60 s deadline of the SDK's 900 ms: the log and localizer closes
  start at once on helper threads and are waited for only until that deadline (a hanging VisionPortal never holds
  STOP); the zero powers and the turret settle READ (zero carry-over; reads still work; skipped when no time is left)
  are synchronous hub I/O - best effort, not bounded by the deadline. After a crash inside the OpMode (writes still
  allowed) an open blocker is BLOCKed only once the indexer has been seen still for 0.3 s within the time left (the
  window starts at the first still reading; a reading after the deadline never counts); if the
  time runs out first it is LEFT RETRACTED (never closed on a feed that may move).
  blocker is closed by the software sequence (B, aim lost, pose lost, faults) - never by STOP.
* **BENCH CHECK (coach):** with the blocker RETRACTED and a ball on the kicker, press STOP: the goBILDA blocker servo
  loses PWM and goes limp - does the crank fall toward BLOCK or stay open, can a ball in flight / the stack push it,
  does anything pinch or jam? Repeat with the blocker at BLOCK and a packed stack (does the stack push the limp pin
  open?). Decide from that whether the driver must press B (blocker closed) before STOP at the end of a match.
* **OPEN BENCH CHECK (drop gate speed, 10 Dec):** on "LR1 Gate Angle Test (web)" a FULL-SPEED jump 60° -> 0° seemed
  not to move the gate, while slow turns (15 and about 100 °/s) did. In earlier matches the old crank worked with instant
  135° jumps (0.30 -> 0.75), so NO slew limiter was added: every OpMode still writes LOCK / UNLOCK in one step. Check
  on the bench: START 65, then TARGET 0 with SPEED_DEG_S 1000 (= one jump), 10 times, with and without the kicker
  running - the kicker shares the Control Hub 4-5 servo pair (one 2 A fuse) with the blocker, so a stall / brown-out of
  that pair is the first suspect. If the jump really fails: move the blocker to a free Expansion Hub pair, then
  consider a rate limit in `LR1Config.blockerPos` writers.
* After the back-off the top ball is out of the kicker's reach: nothing leaves until RB pushes the stack forward.
* "Balls may be inside" (6 Dec: only SHOWN when the scoop goes OUT, it no longer blocks it): set at the start (unknown), by RB storage and by RT; cleared only
  by STACK EMPTY (RB moved the whole path with the blocker open and no ball came) - and only with a pit roller
  calibration (`LR1 Roller Calibrate`). Ejecting (LT / LB) does NOT clear it (nothing proves the
  robot is empty): shoot it empty.
* No turret re-zero mode in the match (HOLD B is the pose reset): zero in INIT (HOLD X) or with the old map.
* Pose unhealthy: robot-centric drive, flywheel 0, turret HOME, blocker shut; aim mode stays on and resumes when the
  pose is healthy again. Turret not zeroed: the turret never moves, nothing shoots.
* Every button held when the TeleOp starts must be released first; while START is held nothing else reacts.
* Tests: `DriverMapLogicTest` (each button / rule), `DriverMapSimTest` (simulated matches with coasting kicker /
  indexer, a one-loop-old indexer encoder and a spinning-up indexer motor - on for every DriverMap test; shots judged from the flywheel RPM at release via the inverse shot table and the ball's real path from a
  moving robot, not from the solver), `DriverMapPedroAimTest` (literal CELL coordinates; 11 x 11 positions x 12
  headings per alliance and CELL vs a hand calculation; still and moving end-to-end shots), `DriverMapShootAllTest`
  (7 Dec: kicker only with the gate open + every gate; RB tap shoots 1 / 2 / 3 / 4 balls with nothing held, both
  alliances; RB again / B stop; dip / aim-loss pause and resume; RB with the flywheel off only stores; scoop swing;
  hard cap and FEED STUCK end the volley). MANUAL: `ManualLogicTest`, `ManualSimTest` (SimRobot with ball 1 resting on
  the kicker; 11 Dec: it waits behind the LOCKED gate - no kicker while locked; RB HOLD shoots 1-4; release / B lock at
  once), `ManualFeedTest`. 11 Dec: `LoopCostSimTest` counts the hub commands per loop (loop-time estimate).

### Old map (`TeleOpLogic`, set `USE_DRIVER_MAP = false`)

| Gamepad 1 | Does |
|---|---|
| left stick | drive, **field-centric** (stick away from you = robot goes away from you); robot-centric automatically while the pose is unhealthy / not set |
| right stick X | turn |
| RB (hold) | slow drive (35 %) |
| **RT (hold)** | **SHOOT**: flywheel to the table RPM for the (virtual-goal) distance; a volley starts on a PRESS with >= 1 ball counted and the turret in the LOAD RANGE; each ball feeds only while the flywheel is ready for the CURRENT target AND the turret is aimed AND every gate passes; release = feed stops at once, blocker BLOCKs when still |
| **LT (hold)** | **INTAKE** with the G407 4-ball limit (rollers reverse at 4, pack checks run by themselves; drive capped to ~0.3 m/s at held 2-3) |
| LB (hold) | eject: rollers out |
| A | flywheel pre-spin on / off (default OFF) |
| B | clear shooter / indexer / roller / blocker faults (not while shooting / intaking / ejecting, at most every 2 s); a turret **CURRENT** fault only while the turret zero is still trusted (no JUMP / LIMIT since the zero) and at most **2 times per OpMode run** (remaining clears on the screen), then pit only. Turret ENCODER / LIMIT / JUMP: pit only (START re-zero) |
| X | target CELL: AUDIENCE / REAR - **the DRIVER selects the UP CELL** (the robot does not sense which CELL is up: switch after every TIP); rumbles, shows "TARGET NOW", stops a running volley (press RT again) |
| Y Y (double press) | scoop: first command from the unknown start state = STOW; then deploy (only with 0 held) / stow. Only with the robot still (sticks idle), no roller grip, not shooting; no feed while it swings |
| D-pad up / down | held count +1 / -1 (fix the G407 count; a pending pack check stays pending) |
| D-pad left / right | aim trim -1 / +1 deg (max 10) |
| BACK | field-centric <-> robot-centric |
| L3 (hold 0.5 s) | driver "forward" = where the robot FRONT points now (drive frame only; the pose is NOT changed) |
| L3 + R3 (hold 1.5 s, robot still) | **RESET POSE**: the robot is on the start mark (`LR1Localizer.resetToStart()`) |
| START (tap, no other button) | turret re-zero mode (pit only): turret limp (FLOAT, never powered), turn it BY HAND onto the mark, **HOLD Y 1.5 s** with the turret still (and, with an old zero, within 20 deg of 180 - skipped after a JUMP / LIMIT fault: the old angle means nothing then) = zero; a refused hold shows "RE-ZERO REFUSED" + why; START tap / B = leave |

**Driver card:** (1) INIT: HOLD X (turret on the mark, if not carried), HOLD A (robot on the start mark). (2) After
every TIP press X so the target is the CELL that is UP now - the game state is NOT sensed. (3) SHOOT = press and hold RT;
release to stop. (4) Never drive into anything with the scoop out.

While START is held nothing else reacts (START + A / B are the Driver Station's gamepad-assignment chords). RT / LT held
into START must be released before they arm. "Robot still" (scoop, pose reset) = the measured Pinpoint speed when there
is one (also with an unhealthy pose), else 0.5 s of idle sticks.

Behaviour (turret limits, shot geometry, flywheel, safety: both maps; shoot sequence, intake / pack check, CELL / trim:
the old map only):

* **Turret auto-aims at the target CELL all the time** (soft limits -90..+90, slow zone, guard, no move before the
  zero). Target behind the robot (outside -90..+90) = "TARGET OUT OF TURRET RANGE" + rumble (again every 1 s
  while SHOOT is held); the turret waits at the soft limit on its own side; nothing feeds. While a pack check / intake
  load runs the aim is clamped into the LOAD RANGE (5 deg inside it; 13 Dec: the soft limit nearest to it) - shown as "turret held in the LOAD RANGE - NOT on the
  HIVE"; the rollers never pull in while the turret is outside the LOAD RANGE.
* **Shot geometry** (`ShotSolver`): from the TURRET AXIS (31.5 mm behind the tracking centre) at the predicted RELEASE
  pose (+0.1 s); table distance = axis distance - 42 mm (ShotTableData's definition); virtual goal
  `CELL - v_robot x tof(distance)` iterated to 0.05 in (cap 10); turret rate feedforward. Gates (a loss stops the
  feed in the same loop): speed < `ShotTableData.MAX_MOVING_SHOT_SPEED_IN_PER_S`, yaw < 60 deg/s, (virtual) distance
  INSIDE the table (no clamped RPM for a shot), <= 35 deg off the CELL axis, turret aimed (AimGate 2 deg / 0.2 s vs
  the WANTED angle), pose healthy.
* **Flywheel**: software controller kP / kI 0.006 (sim 1 Dec - CONFIRM with the LR1BenchShooter step test); ready =
  within 1.5 % + one encoder count of the hub's ~50 ms velocity window (43 RPM, BENCH-MEASURE the real jitter) for
  60 ms, AND the sample of THIS loop inside that band; the target only moves when the table RPM changed by >= 25 RPM.
* **Shoot sequence** = `BlockerSequence`: back-off, RETRACT, dwell, then feed; NO grace any more - after every ball
  the feed waits until the flywheel is ready again; the 0.40 s first-dip and the 1.0 s no-dip timers count only
  kicker-RUNNING time. A ball out = a credible dip (`DipDetector`: 3 % below the MEAN of a full, settled 0.1 s window -
  cleared on ANY retarget > 0.5 %, the newest 50 ms left out of the baseline, at least max(3 %, 2.5 counts = 107 RPM)
  deep and still low on the next reading - one count of jitter is no dip, NaN never counts, works at 10-50 ms loops;
  VERIFY real dips at 2600 RPM are deeper than 4.1 % - a 5 % dip is caught at <= 35 ms loops, 6 % at 50 ms); held 0 after a dip ends the volley. Feeding (re)starts only when that baseline is valid too (ReadyGate's 60 ms alone could restart the kicker before a ball's dip can be seen): after each ball the wheel must be in the band for ~0.15 s. `teleop_*.csv` logs `shots` (G407 shots counted), `dip` and `dipBaseValid` every loop of a volley. Target change or pose-health change = the volley stops and
  needs a fresh RT press. TODO (robot tuning): the sim recommends dwell 0.30 s and back-off 12 ticks.
* **Intake / pack check** (`IntakeControl`): the indexer runs at LOAD power until the stack stalls on the kicker
  (|v| < 20 t/s for 0.10 s - inside MotorGuard's 0.3 s stall rule), rests 0.3 s, runs again while intaking; the stall
  position gives the pack reading (72 mm per ball). A confirmed LOWER stall reading lowers held only when the recheck
  agrees; two pack-check runs that moved the whole path freely without a stall (an empty robot) lower a stuck count to 0. Count edges = indexer current step + speed dip (a stall is not an edge); grips = roller current step; a
  step that grows past 0.8 A = two balls (rejected at held 2-3). With 0 held, 0.3 s of free running = "0 for now".
* **Pose unhealthy / not set:** robot-centric drive, rumble, no auto-aim, no shooting (the old "manual aim" fallback
  is `TeleOpConfig.manualFallbackEnabled`, default OFF).
* Safety as everywhere: `stopAll` (best effort per device: kicker + indexer -> motors -> blocker BLOCK at once - after a
  Driver Station STOP the SDK refuses that BLOCK, its failsafe turns the servo PWM off: see the BENCH CHECK above) +
  vision portal close in finally (VERIFY on the bench with a ball in flight that the immediate BLOCK after the feed
  stop never pinches it), kicker + indexer before the blocker in every loop, Turret / Shooter / MotorGuard subsystems, no NaN command (unit tested), currents only when needed
  (turret every loop while powered or in the slow zone, indexer / rollers while running, shooter every 5th - every loop
  while its speed is low under power), battery
  every 10th, telemetry every 4th loop; loop time shown ("SLOW" > 40 ms). Log: `/sdcard/lr1/teleop_*.csv` (8 Dec:
  + `shooterAmps`, `shooterDiag`).
* Localizer: `LocalizerProvider` = the fused Pinpoint + AprilTag localizer inside a `FallbackLocalizer`: if it cannot
  be built (INIT) or throws at run time it is closed and `PinpointOnlyLocalizer` takes over (the screen says so); a
  vision error alone is handled inside the fused localizer (camera closed, Pinpoint only).

TeleOp VERIFY on the robot / field:

* `FieldConstants` / `StartPoses`: CELL openings (old robot's logs), start mark (13 Dec: rear on the wall, CAD 7.99 in), driver "forward" per
  alliance, Pedro = field centre + 72.
* `ShotTableData` (sim): RPM, time of flight, moving-shot limit; `TeleOpConfig`: release lead 0.1 s, turret axis
  offset, turret kP / kV, pack check (2.93 ticks/mm, 3.6 pitches nip -> kicker, stall 20 t/s for 0.10 s, empty after
  0.3 s), count-edge / grip / two-ball thresholds (G407-S2), SINGLE drive scale 0.13 (does the robot still move?),
  off-axis 35 deg, yaw gate 60 deg/s.
* Flywheel kP / kI 0.006 (bench step test); turret current rule outside the slow zone (2 A for 0.25 s - no false
  trips while accelerating?).
* Scoop positions (`SCOOP_*_POS`) and the real swing time (`SCOOP_PWM_OFF_S` = swing + 0.15 s) with `LR1 Scoop Jog`.
* That Pedro leaves field coordinates in the Pinpoint after AUTO (else HOLD A in INIT on the start mark).
* STOP with a ball in flight (bench): the SDK failsafe leaves the blocker LIMP (it is NOT closed by our code) - the
  BENCH CHECK above.
* Ready band: log getVelocity at a steady 2600 RPM; TODO decide on a 0.1 s mean speed (LR1Config).
* Pinpoint velocity frame (the shot lead assumes FIELD-frame getVelX / getVelY): LR1 Localization + AprilTag Test, no
  tag in view, push the robot SIDEWAYS at a fixed heading, then again at a heading 90 deg different - the "Pinpoint
  vel" line must say "FIELD frame OK" both times; `locvel_*.csv` has getVelX / getVelY, heading and d(pos)/dt per loop.
* TODO (robot tuning, review 4): back-off 40 -> ~12 ticks, blocker dwell 0.71 -> 0.30 s (`LR1Config`), after BL1 / with 4 balls.
## v17 blocker (REX stop) - behind `LR1Config.BLOCKER_V17` (default **false**)

The v17 blocker (BioBuzzBot2 `docs/BLOCKER_V17_PROPOSAL.md`, `docs/SOFTWARE_PLAN.md` items 1-7) is designed but NOT
on the robot yet. With `BLOCKER_V17 = false` every OpMode behaves exactly as v12.1 (drop gate LOCK 85° = 0.283 / UNLOCK 0° = 0.0, no
supervisor; the whole lr1 suite runs unchanged). **To switch it on** (only once the v17 blocker is printed, fitted and
calibrated):

1. Fit the hood spacer and set `LR1Config.BLOCKER_V17_SPACER` (S0 = LR07S0 150 deg, S15 = LR07S15 156 deg, S3 =
   LR07S3 162 deg RETRACT; BLOCK = 19 deg).
2. Run **`LR1 Blocker v17 Cal`** (11 Dec: hidden - remove its `@Disabled` line first) (group "LR1 Bench", NO balls): D-pad +-0.01, RB / LB +-0.001; put the crank at 19
   deg and press **X** (mark BLOCK), at the spacer's RETRACT and press **BACK** (mark RETRACT); the screen prints
   `BLOCKER_V17_POS_AT_0_DEG` / `BLOCKER_V17_POS_PER_DEG` - copy both into `LR1Config` (they are a CALIBRATION
   PLACEHOLDER until then; the INIT line says so). A / Y go to the configured BLOCK / RETRACT (REFUSED while the
   calibration is still the placeholder), B = PWM off. The jog itself is not clamped (it finds the range) and warns
   outside it; the first jog starts from the configured BLOCK. With `BLOCKER_V17 = false` (the v12.1 crank fitted) this
   OpMode does not even create the hardware object - telemetry only: "set BLOCKER_V17 = true after fitting v17".
3. Optional RETRACTED switch at the rear of rail LR86 (review G8, manager decision): a **changeover (SPDT)
   microswitch**, COMMON to ground, on TWO Expansion Hub digital channels (pull-ups, Digital Device):
   **NO contact -> `blockerSwitchNO`**, **NC contact -> `blockerSwitchNC`** (looked up only with the flag on; both
   must be configured). Valid PRESSED = NO LOW and NC HIGH; valid RELEASED = NO HIGH and NC LOW; both HIGH (a cable
   unplugged) or both LOW (a zero-filled failed read) = INVALID: kicker + forward feed inhibited. The decoded reading
   must be the same 3 samples in a row and the press must be fresh (released first after the RETRACT command). Not
   configured = the time + current fallback below.
4. Set `BLOCKER_V17 = true`, build, check the INIT line "Blocker: v17 (REX), spacer ..." in RED / BLUE / MANUAL /
   PARK.

With the flag on, `teleop/BlockerV17` supervises the RED / BLUE and MANUAL brains' outputs every loop (screen line
"Blocker v17"; its faults on the "!!" lines, Y clears):

| SOFTWARE_PLAN item | v17 behaviour |
|---|---|
| 7 RETRACT per spacer | servo position = POS_AT_0 + deg x POS_PER_DEG; every write clamped to BLOCK..RETRACT of the fitted spacer |
| 3 back-off first | an open request backs the stack off 40 ticks with the kicker OFF (unless the brain already did), then RETRACT; never RETRACT right after the kicker ran / the indexer pushed; the kicker is OFF whenever the blocker is not confirmed RETRACTED (MANUAL's at-speed kicker included) |
| 6 RETRACTED confirmation | switch: a FRESH, STABLE press (released first) within 0.75 s of this RETRACT command - the deadline is checked before a press is accepted; a failed read = unknown; a release / lost signal while open = the recovery of item 4 (not a pause). No switch: RETRACT >= 0.75 s ago AND the back-off finished < 1 A (a reading taken UNDER the reverse power); then the **accepted rule (review O1)**: ONE forward move under the 3 A cap back to where the stack was before the back-off (ball 1 back at the kicker), then at most ONE 0.15 s kick (from the first kicker write) and no forward feed until the flywheel dip |
| 4 failed retract | no dip INSIDE the proof window (0.40 s with the switch per open, 0.15 s without per VOLLEY, from the first REAL kicker write - the OpMode stamps it and cuts the kicker AT the write; one loop of overrun past the window is the hardware limit; a late dip does not count), a failed return move or a lost switch: kicker + indexer stop, wait until the encoder shows the feed STILL (0.3 s), then BLOCK, a new back-off that must show encoder travel, RETRACT again (feed inhibited throughout), then "BLOCKER?" + rumble and HOLD - never fires again in this volley. A back-off that does not move = FAULT HOLD with the blocker SHUT (no retract). While the brain is closing the recovery waits. After Y no reopen until the brain closes. A volley with NO ball at the kicker also ends here (Y) |
| idle open (aim on, no RB) | review O3: without a SHOOT ALL volley an unproven open never returns the stack and never kicks (no held-ball launch, no "BLOCKER?" on an empty stack); a volley that starts while open does the return move + the proof kick then |
| every BLOCK | review G9: clears the proof. Review 3: after a proof that SUCCEEDED the reopen gets exactly ONE new proof kick (a volley interrupted by a normal close - aim lost - resumes; the return move may then bring the NEXT ball up, 3 A capped, until it stands at the stopped kicker or one ball pitch on); after a FAILED proof: retry -> HOLD, never again in that volley; a kick used WITHOUT a proof (closed before the dip) is not renewed: the budget is checked before any return move - kicker + feed stay off ("start a new volley") |
| brain closing | review 3: handled FIRST - no new RETRACT (a v17 back-off in progress stays BLOCK), no state advance, nothing moves, the last blocker command stays until the brain's BLOCK; a dip is still judged |
| recovery stillness | review 3: the still dwell starts on the loop AFTER the kicker + indexer zero writes and needs 3 fresh still samples (0.3 s) |
| proof-kick overrun | review 3 (no code change, accepted): there is no hardware pulse limit - the kicker is cut at the first write after the window, so a STALLED loop (e.g. a slow I2C read) lets the one proof kick run one loop longer. Worst case: one kick lasting one stalled loop, into the stainless REX pin, which is sized for the full servo / stack stall |
| 5 3 A cap | blocker shut + forward push (and the O1 return move): cut at 3 A, rest 0.3 s, enforced at the motor write (`ProtectedMotor.fwdCap`) on that write's own reading; the 4 A guard stays for the rest |
| 1 encoder-limited loading | ball 1's REX contact = its nip entry (stack known EMPTY) + nip->stop path (placeholder = nipToKickerPitches x ballPitchMm, VERIFY); a store push stops 3 mm before it; only a real RB release + re-press packs on under the 3 A cap (the brain's packed-stack rest does not count as a re-press) |
| 2 count ignores the stop spike | only the shaft-0 nip edge (current step + speed dip, read under forward power) counts a ball; a spike in the last 5 mm before the contact is ignored (the contact is kept while packing past the hold point). Count starts from STACK EMPTY (preloads = unknown: no encoder limit, the 3 A cap still guards) |
| brain precedence | the brain's BLOCK always wins (also over a v17 fault hold - the fault stays shown); while the brain is CLOSING nothing new moves |

AUTO: PARK / LEAVE BALLS only ever write BLOCK (the v17 position with the flag on). The scoring AUTO (@Disabled) still
uses `BlockerSequence` and is NOT v17-supervised - wire it before re-enabling it with the v17 blocker.

## Deferred (8 Dec bug bash - not for the 13 Dec event)

* The steering-frame jump redesign (BB01 F6: one unhealthy pose sample switches field- / robot-centric live).
* Suppressing the feed while START (TIP: target CELL switch) is held (BB01 F7).
* An electronic 4-ball cap / count in the driver map (BB01 F9) - coach rule for now: stop at four, never scoop with
  balls inside.
* Wall-gap changes for PARK / the scoring AUTO (BB05 #2, BB07 #4).

## Unit tests

`.\gradlew.bat :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.lr1.*"` (pure logic in `lr1.logic`
and `lr1.teleop`; `SimMatchTest` is a fast software sim of the TeleOp from intake to shot against a pure-Java robot).

## Still to verify on the robot

* `LR1 Roller Calibrate` on the real rollers (EMPTY): free current / speed inside the anchors (`rollerFreeAmpsMax`
  0.9 A, `rollerFreeSpeedMinFrac` 0.6), a measured spin-up, the velocity sign; the 0.06 s startup allowance.
* `TURRET_MIN_POWER` 0.10 starts the turret from rest everywhere in its range, including near -90 / +90 deg where the
  harness pulls and with a cold gearbox (else the watchdog latches TURRET ENC - pit only, and it ends turret use until
  a re-zero; raise it, keeping it < 0.15). Seek deadband 1.5 deg: check it does not hunt. TEST_PLAN T4: overshoot at
  the soft limits with the speed cap (power 0 above the cap).
* ENCODER fault on purpose (bench: unplug E-TUR, drive the turret): the next OpMode must show NOT ZEROED and
  START + HOLD Y must accept the re-zero (round 2 N1).
* First TeleOp aim test: a CELL well off 0 deg (e.g. -60 and +60 deg) - catches a wrong `TURRET_SIGN` / motor
  direction, which the start (CELL at ~0 deg) cannot.
* Indexer stall rule at 0.15: no false JAM during back-off / feeding (MotorGuard, 20 ticks/s for 0.3 s). Back-off
  time with 4 balls (timeout 0.5 s).
* Shooter guard: no false trip on a cold spin-up (0.5 s / 1.5 s start-up allowances, 8 A current limit). The fault
  diagnosis thresholds (`ShooterGuard.noCurrentA` 0.3 A, `jamA` 7.5 A): unplug E-SHO -> ENCODER CABLE, unplug M-SHO ->
  POWER CABLE, hold the flywheel -> JAMMED.
* Scoop holding STOW after the component test (servo warm?), and limp after an abort.

## Web shooting tests (10 Dec, branch shoot-web)

Laptop on the robot's Wi-Fi, http://192.168.43.1:8080/dash. INIT / START / STOP from the **Driver Hub** (without it
the robot stops the OpMode after about 30 s, and its STOP is the emergency stop). Dashboard "buttons" are integers:
raise by 1 and save (💾).

**LR1 Shoot Test (web)** (group ShootTestWeb, `bench/LR1BenchShootWeb.java`): after START the flywheel (RPM),
collector, kicker and indexer run; the drop gate stays LOCKED (85). The indexer pushes the stack onto the gate at
INDEXER_HOLD_POWER and stops once packed. FIRE +1 or gamepad RB = one volley: wait for speed, indexer backs off,
gate unlocks (0), feed OPEN_S, feed stops, kicker stops, gate locks. ABORT / LB stops it, CLEAR / X clears a JAM,
RUN false = all off. GATE_SPEED_DEG_S 0 = jump; try 60 if the gate does not move at full speed.

**LR1 Shot Table Builder (web)** (group ShotTableWeb, `bench/LR1BenchShotTableWeb.java`): robot on the AUTO start
mark. INIT: HOLD X = turret zero (if none), HOLD A (still) = start pose (an earlier OpMode's pose is not trusted).
START, push the robot (wheels loose), aim, FIRE, change RPM until it scores; set MADE / SHOTS / NOTE and SAVE (+1
or A). UNDO = HOLD B, pose reset on the start mark = HOLD Y. USE_TABLE_RPM starts from today's table (+ RPM_TRIM);
AIM_TURRET turns the turret to the CELL (needs the zero). Files on the hub: `/sdcard/lr1/shot_points.csv`
(every spot, Pedro pose + table distance, kept between runs) and `shot_table_built.txt` (worked spots, BIN_IN groups,
ready for ShotTableData). Get them with
`adb pull /sdcard/lr1/shot_points.csv` / `adb pull /sdcard/lr1/shot_table_built.txt`.
